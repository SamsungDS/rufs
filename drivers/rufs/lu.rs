// SPDX-License-Identifier: GPL-2.0

//! Per-logical-unit state for the Rust UFS driver.

#![allow(dead_code)]

use crate::dma::{MAX_PRD_ENTRIES, PRDT_DATA_BYTE_COUNT_MAX};
use crate::host::{UfsHostControl, UfsRecovery};
use crate::protocol::scsi::UfsSCSICmd;
use crate::queue::*;
use crate::transport::UfsHwQueue;
use kernel::bindings;
use kernel::block::error::code::BLK_STS_IOERR;
use kernel::block::mq::gen_disk::BoundGenDisk;
use kernel::block::mq::LimitsBuilder;
use kernel::sync::{Arc, Mutex, SpinLockIrq};
use kernel::types::{OwnableRefCounted, Owned};
use kernel::{
    block::{
        error::BlkResult,
        mq::{
            self, dma_map_iter::DmaMapMempool, gen_disk::GenDisk, IdleRequest, Operations,
            RequestQueue, TagSet,
        },
        SECTOR_SIZE,
    },
    sync::aref::ARef,
};
use kernel::{new_mutex, new_spinlock_irq, prelude::*};

const SECTOR_SIZE_U64: u64 = SECTOR_SIZE as u64;
const MAX_DISCARD_SEGMENTS: u16 = 1;
const MAX_SECTORS: u32 = 1024 * 1024 / 512;

#[derive(Clone, Copy, Debug)]
pub(crate) struct UfsLuGeometry {
    logical_block_size: u32,
    physical_block_size: u32,
    alignment: u32,
    capacity_blocks: u64,
    sectors_per_block: u64,
}

impl UfsLuGeometry {
    pub(crate) fn new(
        logical_block_size: u32,
        physical_block_size: u32,
        alignment: u32,
        capacity_blocks: u64,
    ) -> Result<Self> {
        if logical_block_size < SECTOR_SIZE
            || logical_block_size % SECTOR_SIZE != 0
            || !logical_block_size.is_power_of_two()
        {
            return Err(EINVAL);
        }

        if physical_block_size != 0
            && (physical_block_size < logical_block_size
                || physical_block_size % logical_block_size != 0)
        {
            return Err(EINVAL);
        }

        Ok(Self {
            logical_block_size,
            physical_block_size: if physical_block_size == 0 {
                logical_block_size
            } else {
                physical_block_size
            },
            alignment,
            capacity_blocks,
            sectors_per_block: u64::from(logical_block_size / SECTOR_SIZE),
        })
    }

    pub(crate) fn from_logical_block_shift(
        logical_block_shift: u8,
        capacity_blocks: u64,
    ) -> Result<Self> {
        let logical_block_size = 1u32
            .checked_shl(u32::from(logical_block_shift))
            .ok_or(EINVAL)?;

        Self::new(logical_block_size, logical_block_size, 0, capacity_blocks)
    }

    pub(crate) fn logical_block_size(&self) -> u32 {
        self.logical_block_size
    }

    pub(crate) fn physical_block_size(&self) -> u32 {
        self.physical_block_size
    }

    pub(crate) fn alignment(&self) -> u32 {
        self.alignment
    }

    pub(crate) fn capacity_blocks(&self) -> u64 {
        self.capacity_blocks
    }

    pub(crate) fn sectors_per_block(&self) -> u64 {
        self.sectors_per_block
    }

    pub(crate) fn capacity_sectors(&self) -> Option<u64> {
        self.capacity_blocks.checked_mul(self.sectors_per_block)
    }

    pub(crate) fn max_discard_sectors(&self) -> Result<u32> {
        let sectors_per_block = u32::try_from(self.sectors_per_block).map_err(|_| EOVERFLOW)?;
        let remainder = u32::MAX.checked_rem(sectors_per_block).ok_or(EINVAL)?;

        u32::MAX.checked_sub(remainder).ok_or(EOVERFLOW)
    }

    pub(crate) fn sectors_to_logical(&self, sectors: u64) -> u64 {
        sectors / self.sectors_per_block
    }

    pub(crate) fn logical_to_sectors(&self, blocks: u64) -> Option<u64> {
        blocks.checked_mul(self.sectors_per_block)
    }

    pub(crate) fn bytes_to_logical(&self, bytes: u64) -> u64 {
        self.sectors_to_logical(bytes / SECTOR_SIZE_U64)
    }

    pub(crate) fn logical_to_bytes(&self, blocks: u64) -> Option<u64> {
        self.logical_to_sectors(blocks)?
            .checked_mul(SECTOR_SIZE_U64)
    }
}

#[pin_data]
pub(crate) struct UfsLu {
    pub(crate) queue: Arc<UfsQueue>,
    pub(crate) control: Arc<UfsHostControl>,
    pub(crate) recovery: Arc<UfsRecovery>,
    lun: u8,
    geometry: UfsLuGeometry,
    queue_depth: u32,

    #[pin]
    disk: Mutex<Option<BoundGenDisk<UfsLuBlockOps>>>,
}

impl UfsLu {
    pub(crate) fn new(
        queue: Arc<UfsQueue>,
        control: Arc<UfsHostControl>,
        recovery: Arc<UfsRecovery>,
        lun: u8,
        geometry: UfsLuGeometry,
        queue_depth: u32,
    ) -> Result<Arc<Self>> {
        Arc::pin_init(
            try_pin_init!(Self {
                queue,
                control,
                recovery,
                lun,
                geometry,
                queue_depth,
                disk <- new_mutex!(None),
            }),
            GFP_KERNEL,
        )
    }

    pub(crate) fn init_disk(self: &Arc<Self>) -> Result<()> {
        let capacity_sectors = self.geometry.capacity_sectors().ok_or(EOVERFLOW)?;

        let limits = LimitsBuilder::<UfsLuBlockOps>::new()
            .logical_block_size(self.geometry.logical_block_size())?
            .physical_block_size(self.geometry.physical_block_size())?
            .max_hw_discard_sectors(self.geometry.max_discard_sectors()?)
            .discard_granularity(self.geometry.logical_block_size())
            .max_discard_segments(MAX_DISCARD_SEGMENTS)
            .max_hw_sectors(MAX_SECTORS)
            .max_segments(u16::try_from(MAX_PRD_ENTRIES).map_err(|_| EOVERFLOW)?)
            .max_segment_size(PRDT_DATA_BYTE_COUNT_MAX)
            .build()?;

        let request_queue = RequestQueue::new(
            self.queue.tags.clone(),
            limits,
            KBox::new(QueueData::lu(self.clone()), GFP_KERNEL)?,
            self.queue_depth,
        )?;

        let disk =
            GenDisk::new_for_queue(fmt!("ufs{}", self.lun), request_queue, capacity_sectors, ())?;

        let mut current = self.disk.lock();
        if current.is_some() {
            return Err(EBUSY);
        }

        current.replace(disk);
        Ok(())
    }

    pub(crate) fn remove_disk(&self) {
        let disk = self.disk.lock().take();
        drop(disk);
    }

    pub(crate) fn lun(&self) -> u8 {
        self.lun
    }

    pub(crate) fn geometry(&self) -> UfsLuGeometry {
        self.geometry
    }

    fn build_scsi_cmd(&self, command: mq::Command, lba: u64, blocks: u64) -> Result<UfsSCSICmd> {
        let blocks = u32::try_from(blocks).map_err(|_| EINVAL)?;
        let data_len = u32::try_from(
            u64::from(self.geometry.logical_block_size())
                .checked_mul(u64::from(blocks))
                .ok_or(EOVERFLOW)?,
        )
        .map_err(|_| EOVERFLOW)?;

        match command {
            mq::Command::Read => Ok(UfsSCSICmd::read_write(
                self.lun, false, lba, blocks, data_len, false,
            )),
            mq::Command::Write => Ok(UfsSCSICmd::read_write(
                self.lun, true, lba, blocks, data_len, false,
            )),
            mq::Command::Flush => Ok(UfsSCSICmd::flush(self.lun)),
            mq::Command::Discard => Ok(UfsSCSICmd::unmap(self.lun, lba, blocks)),
            _ => Err(ENOTSUPP),
        }
    }
}

pub(crate) struct UfsLuBlockOps;

// Hand a request that never reached the device back to the block layer.
//
// Because the command was not submitted, no hardware completion can race with
// returning the request to blk-mq.
fn complete_unsubmitted(rq: Owned<mq::Request<UfsLuBlockOps>>, e: Error) {
    let requeue = e == EBUSY;
    if rq
        .data_ref()
        .inner
        .lock()
        .prepare_unsubmitted_return(requeue)
        .is_err()
    {
        let recovery = rq.queue_data().recovery().clone();
        let tag = rq.tag() as usize;
        pr_err!(
            "[RUFS] ufs_lu: unsubmitted request owns active DMA tag={}\n",
            tag,
        );
        recovery.require_recovery("unsubmitted request owns active DMA", tag);
        drop(rq);
        return;
    }

    let returned = if requeue {
        UfsRequestData::try_requeue_request(rq)
    } else {
        UfsRequestData::try_end_request(rq, bindings::BLK_STS_IOERR)
    };
    if let Err(rq) = returned {
        let recovery = rq.queue_data().recovery().clone();
        let tag = rq.tag() as usize;
        recovery.require_recovery("unsubmitted request is not returnable", tag);
        drop(rq);
    }
}

#[pin_data]
pub(crate) struct UfsRequestData {
    #[pin]
    pub(crate) inner: SpinLockIrq<UfsRequestInner>,
}

pub(crate) struct TagSetData {
    pub(crate) dma_vec_mempool: DmaMapMempool<MAX_PRD_ENTRIES>,
    pub(crate) queue_map: UfsQueueMap,
    pub(crate) hw_queues: KVec<UfsHwQueue>,
}

enum QueueOwner {
    Dev(Arc<UfsQueue>),
    Lu(Arc<UfsLu>),
}

pub(crate) struct QueueData {
    owner: QueueOwner,
    control: Arc<UfsHostControl>,
    recovery: Arc<UfsRecovery>,
}

impl QueueData {
    pub(crate) fn dev(
        queue: Arc<UfsQueue>,
        control: Arc<UfsHostControl>,
        recovery: Arc<UfsRecovery>,
    ) -> Self {
        Self {
            owner: QueueOwner::Dev(queue),
            control,
            recovery,
        }
    }

    pub(crate) fn lu(lu: Arc<UfsLu>) -> Self {
        let control = lu.control.clone();
        let recovery = lu.recovery.clone();
        Self {
            owner: QueueOwner::Lu(lu),
            control,
            recovery,
        }
    }

    pub(crate) fn queue(&self) -> &UfsQueue {
        self.queue_arc()
    }

    pub(crate) fn queue_arc(&self) -> &Arc<UfsQueue> {
        match &self.owner {
            QueueOwner::Dev(queue) => queue,
            QueueOwner::Lu(lu) => &lu.queue,
        }
    }

    pub(crate) fn control(&self) -> &Arc<UfsHostControl> {
        &self.control
    }

    pub(crate) fn recovery(&self) -> &Arc<UfsRecovery> {
        &self.recovery
    }

    pub(crate) fn dev_queue(&self) -> Option<&Arc<UfsQueue>> {
        match &self.owner {
            QueueOwner::Dev(queue) => Some(queue),
            QueueOwner::Lu(_) => None,
        }
    }

    pub(crate) fn logical_unit(&self) -> Option<&Arc<UfsLu>> {
        match &self.owner {
            QueueOwner::Dev(_) => None,
            QueueOwner::Lu(lu) => Some(lu),
        }
    }
}

#[vtable]
impl Operations for UfsLuBlockOps {
    const MODULE: &'static kernel::ThisModule = crate::RUFS_MODULE;

    type RequestData = UfsRequestData;
    type QueueData = KBox<QueueData>;
    type HwData = KBox<UfsHwQueue>;
    type TagSetData = KBox<TagSetData>;
    type GenDiskData = ();

    fn new_request_data() -> impl PinInit<Self::RequestData> {
        pin_init!(UfsRequestData {
            inner <- new_spinlock_irq!(UfsRequestInner::default()),
        })
    }

    fn queue_rq(
        hw_queue: &UfsHwQueue,
        lu: &QueueData,
        rq: Owned<IdleRequest<Self>>,
        _is_last: bool,
    ) -> BlkResult {
        let command = rq.command();
        let device_command = matches!(
            command,
            mq::Command::DriverIn | mq::Command::DriverOut
        );
        if !lu.control().allows_request_submission(device_command) {
            complete_unsubmitted(rq.start(), EIO);
            return Ok(());
        }
        let sector = rq.sector();
        let sectors = rq.sectors();

        let cmd = match command {
            mq::Command::Read | mq::Command::Write => {
                let Some(lu) = lu.logical_unit() else {
                    return Err(BLK_STS_IOERR);
                };
                let geometry = lu.geometry();
                let mask = geometry.sectors_per_block() - 1;
                if sectors == 0 {
                    rq.start().end_ok();
                    return Ok(());
                }

                if sector.checked_add(u64::from(sectors)).ok_or(EINVAL)?
                    > geometry.capacity_sectors().ok_or(EOVERFLOW)?
                {
                    pr_warn!(
                        "[RUFS] ufs_lu: request exceeds LU {} capacity sector={} sectors={}\n",
                        lu.lun(),
                        sector,
                        sectors,
                    );
                    rq.start().end(bindings::BLK_STS_INVAL);
                    return Ok(());
                }

                if (sector & mask) != 0 || (u64::from(sectors) & mask) != 0 {
                    pr_warn!(
                        "[RUFS] ufs_lu: unaligned request on LU {} sector={} sectors={} spb={}\n",
                        lu.lun(),
                        sector,
                        sectors,
                        geometry.sectors_per_block(),
                    );
                    rq.start().end(bindings::BLK_STS_INVAL);
                    return Ok(());
                }

                let lba = geometry.sectors_to_logical(sector);
                let blocks = geometry.sectors_to_logical(u64::from(sectors));
                lu.build_scsi_cmd(command, lba, blocks)?
            }
            mq::Command::Flush => {
                let Some(lu) = lu.logical_unit() else {
                    return Err(BLK_STS_IOERR);
                };
                lu.build_scsi_cmd(command, 0, 0)?
            }
            mq::Command::Discard => {
                let Some(lu) = lu.logical_unit() else {
                    return Err(BLK_STS_IOERR);
                };
                let geometry = lu.geometry();
                let mask = geometry.sectors_per_block() - 1;
                if sectors == 0 {
                    rq.start().end_ok();
                    return Ok(());
                }

                if sector.checked_add(u64::from(sectors)).ok_or(EINVAL)?
                    > geometry.capacity_sectors().ok_or(EOVERFLOW)?
                {
                    pr_warn!(
                        "[RUFS] ufs_lu: discard exceeds LU {} capacity sector={} sectors={}\n",
                        lu.lun(),
                        sector,
                        sectors,
                    );
                    rq.start().end(bindings::BLK_STS_INVAL);
                    return Ok(());
                }

                if (sector & mask) != 0 || (u64::from(sectors) & mask) != 0 {
                    pr_warn!(
                        "[RUFS] ufs_lu: unaligned discard on LU {} sector={} sectors={} spb={}\n",
                        lu.lun(),
                        sector,
                        sectors,
                        geometry.sectors_per_block(),
                    );
                    rq.start().end(bindings::BLK_STS_INVAL);
                    return Ok(());
                }

                let lba = geometry.sectors_to_logical(sector);
                let blocks = geometry.sectors_to_logical(u64::from(sectors));
                lu.build_scsi_cmd(command, lba, blocks)?
            }
            mq::Command::DriverIn | mq::Command::DriverOut => {
                let rq = rq.start();
                if let Err(e) = UfsRequestData::compose_dev_request(&rq) {
                    complete_unsubmitted(rq, e);
                    return Ok(());
                }
                if let Err((rq, e)) = UfsRequestData::submit(rq, hw_queue) {
                    complete_unsubmitted(rq, e);
                }
                return Ok(());
            }
            _ => {
                pr_warn!("[RUFS] ufs_lu: unsupported request command={:?}\n", command,);
                rq.start().end(bindings::BLK_STS_NOTSUPP);
                return Ok(());
            }
        };

        let rq = rq.start();

        if let Err(e) = UfsRequestData::compose_scsi_cmd(&rq, cmd) {
            complete_unsubmitted(rq, e);
            return Ok(());
        }

        if let Err((rq, e)) = UfsRequestData::submit(rq, hw_queue) {
            complete_unsubmitted(rq, e);
        }

        Ok(())
    }

    fn commit_rqs(_hw_data: &UfsHwQueue, _queue_data: &QueueData) {}

    fn init_hctx(tagset_data: &TagSetData, hctx_idx: u32) -> Result<Self::HwData> {
        let hw_queue = tagset_data
            .hw_queues
            .get(hctx_idx as usize)
            .ok_or(EINVAL)?
            .clone();
        Ok(KBox::new(hw_queue, GFP_KERNEL)?)
    }

    fn complete(rq: ARef<mq::Request<Self>>) {
        let recovery = rq.queue_data().recovery().clone();
        let tag = rq.tag() as usize;
        let rq = match OwnableRefCounted::try_from_shared(rq) {
            Ok(rq) => rq,
            Err(_rq) => {
                pr_err!("[RUFS] ufs_lu: scheduled completion ownership conflict\n");
                recovery.require_recovery("scheduled completion ownership conflict", tag);
                return;
            }
        };
        let scheduled = {
            let mut request = rq.data_ref().inner.lock();
            request.take_scheduled_completion()
        };
        let disposition = match scheduled {
            Ok(disposition) => disposition,
            Err(_) => {
                pr_err!("[RUFS] ufs_lu: invalid scheduled completion state\n");
                recovery.require_recovery("invalid scheduled completion state", tag);
                let cleared = {
                    let mut request = rq.data_ref().inner.lock();
                    request.clear_dma_free()
                };
                if cleared.is_err() {
                    drop(rq);
                    return;
                }
                CompletionDisposition::End(u32::from(bindings::BLK_STS_IOERR))
            }
        };

        match disposition {
            CompletionDisposition::End(status) => {
                let status = u8::try_from(status).unwrap_or(bindings::BLK_STS_IOERR);
                if let Err(rq) = UfsRequestData::try_end_request(rq, status) {
                    recovery.require_recovery("completed request is not returnable", tag);
                    drop(rq);
                }
            }
            CompletionDisposition::Requeue => {
                if let Err(rq) = UfsRequestData::try_requeue_request(rq) {
                    recovery.require_recovery("completed request is not requeueable", tag);
                    drop(rq);
                }
            }
        }
    }

    fn request_timeout(
        tag_set: &TagSet<Self>,
        _queue_id: u32,
        tag: u32,
    ) -> mq::RequestTimeoutStatus {
        let request = match tag_set.try_shared_tag_to_rq(tag) {
            Ok(Some(request)) => request,
            Ok(None) | Err(_) => return mq::RequestTimeoutStatus::RetryLater,
        };
        let recovery = UfsRequestData::timeout(&request, tag);
        drop(request);
        if let Some(recovery) = recovery {
            recovery.require_timeout_recovery(tag as usize);
        }
        mq::RequestTimeoutStatus::RetryLater
    }

    fn poll(
        hw_queue: &UfsHwQueue,
        queue_data: &QueueData,
        batch: &mut mq::IoCompletionBatch<Self>,
    ) -> Result<bool> {
        let Some(lu) = queue_data.logical_unit() else {
            return Err(EIO);
        };
        Ok(lu.queue.poll(
            hw_queue,
            batch,
            queue_data.control(),
            queue_data.recovery(),
        ))
    }

    fn map_queues(tag_set: Pin<&mut TagSet<Self>>) {
        let layout = tag_set.data().queue_map;
        let result = tag_set.update_maps(|mut qmap| {
            let range = layout.range(qmap.kind());
            qmap.set_queue_count(range.count() as u32);
            qmap.set_offset(range.offset() as u32);
            qmap.map_queues();
        });

        if result.is_err() {
            pr_err!("[RUFS] ufs_lu: failed to update blk-mq queue maps\n");
        }
    }
}
