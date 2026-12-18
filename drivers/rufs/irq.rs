// SPDX-License-Identifier: GPL-2.0

#![allow(dead_code)]

use crate::host::{UfsHostControl, UfsRecovery};
use crate::queue::*;
use crate::reg::*;
use crate::task_management::TaskManagement;
use crate::transport::{McqInterruptQueue, UfsTransferConfig};
use crate::uic::*;
use kernel::irq::{self, Flags, IrqRequest, IrqReturn, ThreadedIrqReturn};
use kernel::sync::atomic::{Acquire, Atomic, Relaxed, Release};
use kernel::sync::{Arc, Mutex, SpinLockIrq};
use kernel::{c_str, new_mutex, new_spinlock_irq, prelude::*};

#[derive(Clone, Copy)]
pub(crate) enum UfsInterruptPolicy {
    EagerAck,
    ThreadedAck,
}

#[pin_data]
struct UfsUicHandler {
    reg: Arc<UfsReg>,
    uic: Arc<UfsUic>,
    policy: UfsInterruptPolicy,
    pending_interrupts: Atomic<u32>,
}

struct UfsSdbQueueHandler {
    reg: Arc<UfsReg>,
    queue: Arc<UfsQueue>,
    control: Arc<UfsHostControl>,
    recovery: Arc<UfsRecovery>,
    pending_interrupts: Atomic<u32>,
}

struct UfsMcqGlobalHandler {
    reg: Arc<UfsReg>,
    queue: Arc<UfsQueue>,
    control: Arc<UfsHostControl>,
    recovery: Arc<UfsRecovery>,
    pending_interrupts: Atomic<u32>,
    per_queue_irqs_active: Atomic<bool>,
}

enum UfsQueueHandlerKind {
    Sdb(UfsSdbQueueHandler),
    Mcq(UfsMcqGlobalHandler),
}

#[pin_data]
struct UfsQueueHandler {
    kind: UfsQueueHandlerKind,
}

#[pin_data]
struct UfsTmHandler {
    reg: Arc<UfsReg>,
    task_management: Arc<TaskManagement>,
    policy: UfsInterruptPolicy,
    pending_interrupts: Atomic<u32>,
}

#[pin_data]
struct UfsErrorHandler {
    reg: Arc<UfsReg>,
    queue: Arc<UfsQueue>,
    control: Arc<UfsHostControl>,
    recovery: Arc<UfsRecovery>,
    #[pin]
    pending_events: SpinLockIrq<Option<UfsControllerEvents>>,
}

#[pin_data]
struct UfsMcqQueueHandler {
    queue: Arc<UfsQueue>,
    control: Arc<UfsHostControl>,
    recovery: Arc<UfsRecovery>,
    interrupt_queue: McqInterruptQueue,
}

impl UfsMcqQueueHandler {
    fn new(
        queue: Arc<UfsQueue>,
        control: Arc<UfsHostControl>,
        recovery: Arc<UfsRecovery>,
        interrupt_queue: McqInterruptQueue,
    ) -> impl PinInit<Self, Error> {
        try_pin_init!(Self {
            queue,
            control,
            recovery,
            interrupt_queue,
        })
    }
}

fn record_pending_interrupts(pending_interrupts: &Atomic<u32>, interrupt_status: u32) {
    let mut pending = pending_interrupts.load(Relaxed);
    loop {
        match pending_interrupts.cmpxchg(pending, pending | interrupt_status, Release) {
            Ok(_) => break,
            Err(current) => pending = current,
        }
    }
}

fn record_controller_events(
    pending_events: &SpinLockIrq<Option<UfsControllerEvents>>,
    events: UfsControllerEvents,
) {
    let mut pending = pending_events.lock();
    match (&mut *pending).as_mut() {
        Some(current) => current.merge(events),
        None => *pending = Some(events),
    }
}

fn registration_flags(policy: UfsInterruptPolicy) -> Flags {
    match policy {
        UfsInterruptPolicy::EagerAck => Flags::SHARED,
        UfsInterruptPolicy::ThreadedAck => Flags::SHARED | Flags::ONESHOT,
    }
}

fn warn_mcq_irq_fallback(stage: &str, error: Error) {
    pr_warn!(
        "[RUFS] ufs_irq: per-CQ IRQ {} failed errno={}, use global completion handler\n",
        stage,
        error.to_errno(),
    );
}

impl irq::ThreadedHandler for UfsUicHandler {
    fn handle(&self) -> ThreadedIrqReturn {
        let interrupt_status = self.reg.read_uic_interrupts();
        if interrupt_status == 0 {
            return ThreadedIrqReturn::None;
        }

        record_pending_interrupts(&self.pending_interrupts, interrupt_status);

        if matches!(self.policy, UfsInterruptPolicy::EagerAck) {
            self.reg.confirm_uic_interrupts(interrupt_status);
        }

        ThreadedIrqReturn::WakeThread
    }

    fn handle_threaded(&self) -> IrqReturn {
        loop {
            let interrupt_status = self.pending_interrupts.xchg(0, Acquire);
            if interrupt_status == 0 {
                break;
            }

            if matches!(self.policy, UfsInterruptPolicy::ThreadedAck) {
                self.reg.confirm_uic_interrupts(interrupt_status);
            }

            if self.uic.handle_uic_completion(interrupt_status) {
                self.uic.complete_uic_cmd();
            }
        }

        IrqReturn::Handled
    }
}

impl irq::ThreadedHandler for UfsQueueHandler {
    fn handle(&self) -> ThreadedIrqReturn {
        match &self.kind {
            UfsQueueHandlerKind::Sdb(handler) => handler.handle(),
            UfsQueueHandlerKind::Mcq(handler) => handler.handle(),
        }
    }

    fn handle_threaded(&self) -> IrqReturn {
        match &self.kind {
            UfsQueueHandlerKind::Sdb(handler) => handler.handle_threaded(),
            UfsQueueHandlerKind::Mcq(handler) => handler.handle_threaded(),
        }
    }
}

impl UfsQueueHandler {
    fn activate_per_queue_irqs(&self) -> Result<()> {
        let UfsQueueHandlerKind::Mcq(handler) = &self.kind else {
            return Err(EINVAL);
        };
        handler.per_queue_irqs_active.store(true, Release);
        Ok(())
    }

    fn deactivate_per_queue_irqs(&self) {
        if let UfsQueueHandlerKind::Mcq(handler) = &self.kind {
            handler.per_queue_irqs_active.store(false, Release);
        }
    }
}

impl UfsSdbQueueHandler {
    fn handle(&self) -> ThreadedIrqReturn {
        let interrupt_status = self.reg.read_sdb_queue_interrupts();
        if interrupt_status == 0 {
            return ThreadedIrqReturn::None;
        }

        // SDB completion identity remains available in the doorbell and
        // outstanding bitmap after the global status bit is cleared.
        self.reg.confirm_sdb_queue_interrupts(interrupt_status);
        record_pending_interrupts(&self.pending_interrupts, interrupt_status);
        ThreadedIrqReturn::WakeThread
    }

    fn handle_threaded(&self) -> IrqReturn {
        while self.pending_interrupts.xchg(0, Acquire) != 0 {
            self.queue.complete(&self.control, &self.recovery);
        }
        IrqReturn::Handled
    }
}

impl UfsMcqGlobalHandler {
    fn handle(&self) -> ThreadedIrqReturn {
        let interrupt_status = self.reg.read_mcq_queue_interrupts();
        if interrupt_status == 0 {
            return ThreadedIrqReturn::None;
        }

        // Clear the global MCQ event before any threaded action runs. A later
        // CQ event can then assert a new IRQ.
        self.reg.confirm_mcq_queue_interrupts(interrupt_status);
        if self.per_queue_irqs_active.load(Acquire)
            && !has_mcq_deferred_queue_interrupt(interrupt_status)
        {
            return ThreadedIrqReturn::Handled;
        }

        record_pending_interrupts(&self.pending_interrupts, interrupt_status);
        ThreadedIrqReturn::WakeThread
    }

    fn handle_threaded(&self) -> IrqReturn {
        loop {
            let interrupt_status = self.pending_interrupts.xchg(0, Acquire);
            if interrupt_status == 0 {
                break;
            }
            self.reg
                .confirm_mcq_deferred_queue_interrupts(interrupt_status);
            if !self.per_queue_irqs_active.load(Acquire) {
                self.queue.complete(&self.control, &self.recovery);
            }
        }
        IrqReturn::Handled
    }
}

impl irq::ThreadedHandler for UfsTmHandler {
    fn handle(&self) -> ThreadedIrqReturn {
        let interrupt_status = self.reg.read_tm_interrupts();
        if interrupt_status == 0 {
            return ThreadedIrqReturn::None;
        }

        record_pending_interrupts(&self.pending_interrupts, interrupt_status);
        if matches!(self.policy, UfsInterruptPolicy::EagerAck) {
            self.reg.confirm_tm_interrupts(interrupt_status);
        }
        ThreadedIrqReturn::WakeThread
    }

    fn handle_threaded(&self) -> IrqReturn {
        loop {
            let interrupt_status = self.pending_interrupts.xchg(0, Acquire);
            if interrupt_status == 0 {
                break;
            }
            if matches!(self.policy, UfsInterruptPolicy::ThreadedAck) {
                self.reg.confirm_tm_interrupts(interrupt_status);
            }
            self.task_management.complete();
        }
        IrqReturn::Handled
    }
}

impl irq::ThreadedHandler for UfsErrorHandler {
    fn handle(&self) -> ThreadedIrqReturn {
        let interrupt_status = self.reg.read_error_interrupts();
        if interrupt_status == 0 {
            return ThreadedIrqReturn::None;
        }

        let events = self.reg.capture_controller_events(interrupt_status);
        record_controller_events(&self.pending_events, events);
        self.reg.confirm_error_interrupts(interrupt_status);

        ThreadedIrqReturn::WakeThread
    }

    fn handle_threaded(&self) -> IrqReturn {
        loop {
            let Some(events) = self.pending_events.lock().take() else {
                break;
            };
            pr_warn!(
                "[RUFS] ufs_irq: controller event status=0x{:x} repeated={}\n",
                events.interrupt_status,
                events.repeated,
            );
            if let Some(errors) = events.uic_errors {
                pr_warn!(
                    "[RUFS] ufs_irq: UIC error phy=0x{:08x} dl=0x{:08x} nl=0x{:08x} tl=0x{:08x} dme=0x{:08x}\n",
                    errors.phy,
                    errors.data_link,
                    errors.network,
                    errors.transport,
                    errors.dme,
                );
            }
            if let Some(error) = events.utp_error {
                pr_warn!(
                    "[RUFS] ufs_irq: UTP error code=0x{:x} lun=0x{:02x} tag=0x{:02x} iid=0x{:x} ext_iid=0x{:x}\n",
                    error.error_code,
                    error.lun,
                    error.task_tag,
                    error.iid,
                    error.ext_iid,
                );
            }
            if events.requires_recovery() {
                // Preserve any definitive completion that was already made
                // visible with the controller event before Host recovery
                // commits the remaining requests to controller restoration.
                self.queue.complete(&self.control, &self.recovery);
                self.recovery
                    .require_controller_recovery(events);
            }
        }

        IrqReturn::Handled
    }
}

impl irq::ThreadedHandler for UfsMcqQueueHandler {
    fn handle(&self) -> ThreadedIrqReturn {
        match self.interrupt_queue.acknowledge_completion() {
            Ok(true) | Err(_) => ThreadedIrqReturn::WakeThread,
            Ok(false) => ThreadedIrqReturn::None,
        }
    }

    fn handle_threaded(&self) -> IrqReturn {
        self.queue
            .complete_queue(&self.interrupt_queue, &self.control, &self.recovery);
        IrqReturn::Handled
    }
}

#[pin_data]
pub(crate) struct UfsIrq<'a> {
    #[pin]
    uic: Mutex<Option<Arc<irq::ThreadedRegistration<'a, UfsUicHandler>>>>,
    #[pin]
    queue: Mutex<Option<Arc<irq::ThreadedRegistration<'a, UfsQueueHandler>>>>,
    #[pin]
    task_management: Mutex<Option<Arc<irq::ThreadedRegistration<'a, UfsTmHandler>>>>,
    #[pin]
    error: Mutex<Option<Arc<irq::ThreadedRegistration<'a, UfsErrorHandler>>>>,
    #[pin]
    mcq_queues: Mutex<KVec<Arc<irq::ThreadedRegistration<'a, UfsMcqQueueHandler>>>>,
}

impl<'a> UfsIrq<'a> {
    pub(crate) fn new() -> Result<Arc<Self>> {
        Arc::pin_init(
            try_pin_init!(Self {
                uic <- new_mutex!(None),
                queue <- new_mutex!(None),
                task_management <- new_mutex!(None),
                error <- new_mutex!(None),
                mcq_queues <- new_mutex!(KVec::new()),
            }),
            GFP_KERNEL,
        )
    }

    pub(crate) fn request_uic_irq(
        &self,
        request: IrqRequest<'a>,
        reg: Arc<UfsReg>,
        uic: Arc<UfsUic>,
        policy: UfsInterruptPolicy,
    ) -> Result<()> {
        let handler = try_pin_init!(UfsUicHandler {
            reg,
            uic,
            policy,
            pending_interrupts: Atomic::new(0),
        });

        // SAFETY: The registration is stored until shutdown and cannot be
        // forgotten while its handler is registered.
        let irq = unsafe {
            irq::ThreadedRegistration::new(
                request,
                registration_flags(policy),
                c_str!("rufs-uic"),
                handler,
            )
        };

        let reg = Arc::pin_init(irq, GFP_KERNEL)?;
        self.uic.lock().replace(reg);

        Ok(())
    }

    pub(crate) fn request_queue_irq(
        &self,
        request: IrqRequest<'a>,
        reg: Arc<UfsReg>,
        queue: Arc<UfsQueue>,
        control: Arc<UfsHostControl>,
        recovery: Arc<UfsRecovery>,
        config: UfsTransferConfig,
        policy: UfsInterruptPolicy,
    ) -> Result<()> {
        let kind = match config {
            UfsTransferConfig::Sdb { .. } => UfsQueueHandlerKind::Sdb(UfsSdbQueueHandler {
                reg,
                queue,
                control,
                recovery,
                pending_interrupts: Atomic::new(0),
            }),
            UfsTransferConfig::Mcq(_) => UfsQueueHandlerKind::Mcq(UfsMcqGlobalHandler {
                reg,
                queue,
                control,
                recovery,
                pending_interrupts: Atomic::new(0),
                per_queue_irqs_active: Atomic::new(false),
            }),
        };
        let handler = try_pin_init!(UfsQueueHandler { kind });

        // SAFETY: The registration is stored until shutdown and cannot be
        // forgotten while its handler is registered.
        let irq = unsafe {
            irq::ThreadedRegistration::new(
                request,
                registration_flags(policy),
                c_str!("rufs-queue"),
                handler,
            )
        };

        let reg = Arc::pin_init(irq, GFP_KERNEL)?;
        self.queue.lock().replace(reg);

        Ok(())
    }

    pub(crate) fn request_tm_irq(
        &self,
        request: IrqRequest<'a>,
        reg: Arc<UfsReg>,
        task_management: Arc<TaskManagement>,
        policy: UfsInterruptPolicy,
    ) -> Result<()> {
        let handler = try_pin_init!(UfsTmHandler {
            reg,
            task_management,
            policy,
            pending_interrupts: Atomic::new(0),
        });

        // SAFETY: The registration is stored until shutdown and cannot be
        // forgotten while its handler is registered.
        let irq = unsafe {
            irq::ThreadedRegistration::new(
                request,
                registration_flags(policy),
                c_str!("rufs-tm"),
                handler,
            )
        };

        let reg = Arc::pin_init(irq, GFP_KERNEL)?;
        self.task_management.lock().replace(reg);
        Ok(())
    }

    pub(crate) fn request_error_irq(
        &self,
        request: IrqRequest<'a>,
        reg: Arc<UfsReg>,
        queue: Arc<UfsQueue>,
        control: Arc<UfsHostControl>,
        recovery: Arc<UfsRecovery>,
        policy: UfsInterruptPolicy,
    ) -> Result<()> {
        let handler = try_pin_init!(UfsErrorHandler {
            reg,
            queue,
            control,
            recovery,
            pending_events <- new_spinlock_irq!(None),
        });

        // SAFETY: The registration is stored until shutdown and cannot be
        // forgotten while its handler is registered.
        let irq = unsafe {
            irq::ThreadedRegistration::new(
                request,
                registration_flags(policy),
                c_str!("rufs-error"),
                handler,
            )
        };

        let reg = Arc::pin_init(irq, GFP_KERNEL)?;
        self.error.lock().replace(reg);
        Ok(())
    }

    pub(crate) fn request_mcq_queue_irqs<F>(
        &self,
        queue: Arc<UfsQueue>,
        control: Arc<UfsHostControl>,
        recovery: Arc<UfsRecovery>,
        interrupt_queues: &[McqInterruptQueue],
        mut request: F,
    ) -> Result<()>
    where
        F: FnMut() -> Result<IrqRequest<'a>>,
    {
        if interrupt_queues.is_empty() {
            return Ok(());
        }

        let queue_irq = self.queue.lock().as_ref().cloned().ok_or(ENODEV)?;
        if !self.mcq_queues.lock().is_empty() {
            return Err(EBUSY);
        }
        let mut registrations = KVec::new();

        for interrupt_queue in interrupt_queues {
            let handler = UfsMcqQueueHandler::new(
                queue.clone(),
                control.clone(),
                recovery.clone(),
                McqInterruptQueue::clone(interrupt_queue),
            );
            let request = match request() {
                Ok(request) => request,
                Err(e) => {
                    warn_mcq_irq_fallback("setup", e);
                    return Ok(());
                }
            };
            // SAFETY: The registration is stored until shutdown and cannot be
            // forgotten while its handler is registered.
            let irq = unsafe {
                irq::ThreadedRegistration::new(
                    request,
                    Flags::SHARED | Flags::ONESHOT,
                    c_str!("rufs-mcq-cq"),
                    handler,
                )
            };
            let registration = match Arc::pin_init(irq, GFP_KERNEL) {
                Ok(registration) => registration,
                Err(e) => {
                    warn_mcq_irq_fallback("setup", e);
                    return Ok(());
                }
            };
            if let Err(e) = registrations.push(registration, GFP_KERNEL) {
                warn_mcq_irq_fallback("setup", e.into());
                return Ok(());
            }
        }

        {
            let mut mcq_queues = self.mcq_queues.lock();
            if !mcq_queues.is_empty() {
                return Err(EBUSY);
            }
            *mcq_queues = registrations;
        }
        queue_irq.handler().activate_per_queue_irqs()?;

        // Close the transition race with completions that became pending
        // before their per-CQ action was visible on the shared IRQ.
        let wake_result = {
            let mcq_queues = self.mcq_queues.lock();
            let mut result = Ok(());
            for registration in mcq_queues.iter() {
                if let Err(e) = registration.wake_thread() {
                    result = Err(e);
                    break;
                }
            }
            result
        };
        if let Err(e) = wake_result {
            queue_irq.handler().deactivate_per_queue_irqs();
            let registrations = core::mem::take(&mut *self.mcq_queues.lock());
            drop(registrations);
            warn_mcq_irq_fallback("activation", e);
            return Ok(());
        }

        pr_info!(
            "[RUFS] ufs_irq: registered {} per-CQ handlers on shared IRQ\n",
            interrupt_queues.len(),
        );
        Ok(())
    }

    pub(crate) fn shutdown(&self) {
        // Drop outside the registration locks because `free_irq()` waits for
        // the corresponding primary and threaded handlers to finish.
        let mcq_queues = core::mem::take(&mut *self.mcq_queues.lock());
        let error = self.error.lock().take();
        let task_management = self.task_management.lock().take();
        let queue = self.queue.lock().take();
        let uic = self.uic.lock().take();
        drop(mcq_queues);
        drop(error);
        drop(task_management);
        drop(queue);
        drop(uic);
    }
}
