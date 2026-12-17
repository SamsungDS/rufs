// SPDX-License-Identifier: GPL-2.0

//! UfsHost: Top-level host controller manager.

#![allow(dead_code)]

use kernel::io::poll::read_poll_timeout;
use kernel::sync::{Arc, Mutex, MutexGuard, SpinLock};
use kernel::time::{delay::*, Delta};
use kernel::types::ScopeGuard;
use kernel::workqueue::{impl_has_work, new_work, OwnedQueue, Queue, Work, WorkItem};
use kernel::{bindings, irq, new_mutex, new_spinlock, prelude::*};
use pin_init::pin_init_scope;

use crate::device::*;
use crate::dma::*;
use crate::irq::*;
use crate::lu::*;
use crate::protocol::query::UfsDevCmd;
use crate::queue::*;
use crate::reg::*;
use crate::resource::HostResources;
use crate::task_management::TaskManagement;
use crate::transport::UfsTransferConfig;
use crate::uic::*;
use crate::variant::{NotifyPhase, UfsVariantOps};

const HBA_ENABLE_DELAY_US: i64 = 1000;
const LINK_STARTUP_RETRIES: usize = 3;
const SHUTDOWN_DRAIN_INTERVAL_MS: i64 = 1;
const SHUTDOWN_DRAIN_TIMEOUT_SECS: i64 = 30;

#[derive(Clone, Copy, Debug)]
enum RecoveryTrigger {
    None,
    Timeout {
        tag: usize,
    },
    Driver {
        reason: &'static str,
        source_queue: Option<u32>,
        context: usize,
    },
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct RecoveryCause {
    trigger: RecoveryTrigger,
    controller_events: Option<UfsControllerEvents>,
}

impl RecoveryCause {
    fn timeout(tag: usize) -> Self {
        Self {
            trigger: RecoveryTrigger::Timeout { tag },
            controller_events: None,
        }
    }

    fn driver(reason: &'static str, source_queue: Option<u32>, context: usize) -> Self {
        Self {
            trigger: RecoveryTrigger::Driver {
                reason,
                source_queue,
                context,
            },
            controller_events: None,
        }
    }

    fn controller_event(events: UfsControllerEvents) -> Self {
        Self {
            trigger: RecoveryTrigger::None,
            controller_events: Some(events),
        }
    }

    pub(crate) fn name(&self) -> &'static str {
        if self.controller_events.is_some() {
            return "controller event";
        }
        match self.trigger {
            RecoveryTrigger::None => "unspecified recovery event",
            RecoveryTrigger::Timeout { .. } => "request timeout",
            RecoveryTrigger::Driver { reason, .. } => reason,
        }
    }

    pub(crate) fn uic_errors(&self) -> Option<UicErrorStatus> {
        self.controller_events.and_then(|events| events.uic_errors)
    }

    pub(crate) fn is_timeout(&self) -> bool {
        self.controller_events.is_none()
            && matches!(self.trigger, RecoveryTrigger::Timeout { .. })
    }

    fn requires_device_reset(&self) -> bool {
        self.controller_events
            .is_some_and(|events| events.requires_device_reset())
    }

    pub(crate) fn source_queue(&self) -> Option<u32> {
        match self.trigger {
            RecoveryTrigger::Driver { source_queue, .. } => source_queue,
            RecoveryTrigger::None | RecoveryTrigger::Timeout { .. } => None,
        }
    }

    pub(crate) fn context(&self) -> usize {
        match self.trigger {
            RecoveryTrigger::Timeout { tag } => tag,
            RecoveryTrigger::Driver { context, .. } => context,
            RecoveryTrigger::None => 0,
        }
    }

    fn merge(mut self, other: Self) -> Self {
        if let Some(events) = other.controller_events {
            match self.controller_events.as_mut() {
                Some(current) => current.merge(events),
                None => self.controller_events = Some(events),
            }
        }

        self.trigger = match (self.trigger, other.trigger) {
            (current @ RecoveryTrigger::Driver { .. }, _) => current,
            (_, driver @ RecoveryTrigger::Driver { .. }) => driver,
            (current @ RecoveryTrigger::Timeout { .. }, _) => current,
            (_, timeout @ RecoveryTrigger::Timeout { .. }) => timeout,
            (RecoveryTrigger::None, RecoveryTrigger::None) => RecoveryTrigger::None,
        };
        self
    }
}

#[derive(Clone, Copy)]
pub(crate) enum RecoveryPhase {
    Idle,
    Requested(RecoveryCause),
    Quiescing(RecoveryCause),
    Recovering(RecoveryCause),
    Resuming(RecoveryCause),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum UfsHostState {
    Initializing,
    Online,
    Draining,
    Stopping,
    Failed,
    Stopped,
}

pub(crate) struct UfsHostControlState {
    pub(crate) host_state: UfsHostState,
    pub(crate) recovery_phase: RecoveryPhase,
    pub(crate) pending_cause: Option<RecoveryCause>,
}

pub(crate) enum RecoveryOutcome {
    Pending(RecoveryCause),
    Resume,
    Stop,
    Invalid,
}

impl UfsHostControlState {
    fn new() -> Self {
        Self {
            host_state: UfsHostState::Initializing,
            recovery_phase: RecoveryPhase::Idle,
            pending_cause: None,
        }
    }

    fn cause(&self) -> Option<RecoveryCause> {
        match self.recovery_phase {
            RecoveryPhase::Idle => None,
            RecoveryPhase::Requested(cause)
            | RecoveryPhase::Quiescing(cause)
            | RecoveryPhase::Recovering(cause)
            | RecoveryPhase::Resuming(cause) => Some(cause),
        }
    }

    fn request(&mut self, cause: RecoveryCause) -> (bool, bool) {
        if !matches!(
            self.host_state,
            UfsHostState::Online | UfsHostState::Draining
        ) {
            return (false, false);
        }
        match self.recovery_phase {
            RecoveryPhase::Idle => {
                self.recovery_phase = RecoveryPhase::Requested(cause);
                (true, true)
            }
            RecoveryPhase::Requested(current) => {
                self.recovery_phase = RecoveryPhase::Requested(current.merge(cause));
                (true, false)
            }
            RecoveryPhase::Quiescing(current) => {
                self.recovery_phase = RecoveryPhase::Quiescing(current.merge(cause));
                (true, false)
            }
            RecoveryPhase::Recovering(_) | RecoveryPhase::Resuming(_) => {
                self.pending_cause = Some(match self.pending_cause {
                    Some(current) => current.merge(cause),
                    None => cause,
                });
                (true, false)
            }
        }
    }

    pub(crate) fn begin(&mut self) -> Option<RecoveryCause> {
        let RecoveryPhase::Requested(cause) = self.recovery_phase else {
            return None;
        };
        self.recovery_phase = RecoveryPhase::Quiescing(cause);
        Some(cause)
    }

    pub(crate) fn start_plan(&mut self) -> Option<RecoveryCause> {
        let RecoveryPhase::Quiescing(cause) = self.recovery_phase else {
            return None;
        };
        self.recovery_phase = RecoveryPhase::Recovering(cause);
        Some(cause)
    }

    pub(crate) fn refresh_plan(&mut self, cause: RecoveryCause) -> RecoveryCause {
        let cause = match self.pending_cause.take() {
            Some(pending) => cause.merge(pending),
            None => cause,
        };
        if matches!(self.recovery_phase, RecoveryPhase::Recovering(_)) {
            self.recovery_phase = RecoveryPhase::Recovering(cause);
        }
        cause
    }

    pub(crate) fn prepare_resume(&mut self) -> RecoveryOutcome {
        if matches!(self.host_state, UfsHostState::Stopping | UfsHostState::Stopped) {
            self.pending_cause = None;
            self.recovery_phase = RecoveryPhase::Idle;
            return RecoveryOutcome::Stop;
        }
        match self.recovery_phase {
            RecoveryPhase::Recovering(current) => match self.pending_cause.take() {
                Some(cause) => {
                    let cause = current.merge(cause);
                    self.recovery_phase = RecoveryPhase::Recovering(cause);
                    RecoveryOutcome::Pending(cause)
                }
                None => {
                    self.recovery_phase = RecoveryPhase::Resuming(current);
                    RecoveryOutcome::Resume
                }
            },
            _ => RecoveryOutcome::Invalid,
        }
    }

    pub(crate) fn commit_resume(&mut self) -> RecoveryOutcome {
        if matches!(self.host_state, UfsHostState::Stopping | UfsHostState::Stopped) {
            self.pending_cause = None;
            self.recovery_phase = RecoveryPhase::Idle;
            return RecoveryOutcome::Stop;
        }
        let RecoveryPhase::Resuming(current) = self.recovery_phase else {
            return RecoveryOutcome::Invalid;
        };
        match self.pending_cause.take() {
            Some(cause) => {
                let cause = current.merge(cause);
                self.recovery_phase = RecoveryPhase::Recovering(cause);
                RecoveryOutcome::Pending(cause)
            }
            None => {
                self.recovery_phase = RecoveryPhase::Idle;
                RecoveryOutcome::Resume
            }
        }
    }

    /// Finish a controller reset that made every old transfer unreachable.
    ///
    /// Additional request timeouts observed while normal dispatch was
    /// quiesced belong to the old controller generation and are covered by
    /// the reset. A driver or UIC fault is independent evidence that the
    /// restored controller is not trustworthy.
    pub(crate) fn finish_controller_reset(&mut self) -> RecoveryOutcome {
        if matches!(self.host_state, UfsHostState::Stopping | UfsHostState::Stopped) {
            self.pending_cause = None;
            self.recovery_phase = RecoveryPhase::Idle;
            return RecoveryOutcome::Stop;
        }
        let RecoveryPhase::Recovering(current) = self.recovery_phase else {
            return RecoveryOutcome::Invalid;
        };
        match self.pending_cause.take() {
            Some(cause) if !cause.is_timeout() => {
                let cause = current.merge(cause);
                self.recovery_phase = RecoveryPhase::Recovering(cause);
                RecoveryOutcome::Pending(cause)
            }
            Some(_) | None => {
                self.recovery_phase = RecoveryPhase::Idle;
                RecoveryOutcome::Resume
            }
        }
    }

    fn fail(&mut self, _cause: RecoveryCause) {
        self.pending_cause = None;
        self.recovery_phase = RecoveryPhase::Idle;
        if !matches!(self.host_state, UfsHostState::Stopping | UfsHostState::Stopped) {
            self.host_state = UfsHostState::Failed;
        }
    }
}

fn stop_hba_controller(reg: &UfsReg) {
    if !reg.ctrl_enabled() {
        return;
    }

    reg.disable_interrupts();
    reg.clear_all_interrupts();
    reg.disable_run_stop();
    reg.ctrl_disable();
    if let Err(e) = reg.wait_for_ctrl_disable(10, 1) {
        pr_err!(
            "[RUFS] ufs_host: controller disable failed errno={}\n",
            e.to_errno()
        );
    }
}

fn enable_hba_controller(resources: &HostResources, reg: &UfsReg) -> Result {
    resources.variant().device_reset()?;
    resources
        .variant()
        .hce_enable_notify(reg, NotifyPhase::Pre)?;
    reg.ctrl_enable();
    fsleep(Delta::from_micros(HBA_ENABLE_DELAY_US));
    reg.wait_for_ctrl_enable(1000, 50)?;
    resources
        .variant()
        .hce_enable_notify(reg, NotifyPhase::Post)
}

fn start_link(resources: &HostResources, reg: &UfsReg, uic: &Arc<UfsUic>) -> Result<bool> {
    resources
        .variant()
        .link_startup_notify(reg, uic, NotifyPhase::Pre)?;
    uic.link_startup()?;
    resources
        .variant()
        .link_startup_notify(reg, uic, NotifyPhase::Post)?;
    resources.variant().link_startup_valid(uic)
}

#[pin_data]
pub(crate) struct UfsHostControl {
    #[pin]
    control_lock: Mutex<()>,
    #[pin]
    pub(crate) state: SpinLock<UfsHostControlState>,
}

impl UfsHostControl {
    fn new() -> Result<Arc<Self>> {
        Arc::pin_init(
            try_pin_init!(Self {
                control_lock <- new_mutex!(()),
                state <- new_spinlock!(UfsHostControlState::new()),
            }),
            GFP_KERNEL,
        )
    }

    pub(crate) fn recovery_active(&self) -> bool {
        self.state.lock().cause().is_some()
    }

    pub(crate) fn allows_normal_completion(&self) -> bool {
        let control = self.state.lock();
        matches!(
            control.host_state,
            UfsHostState::Initializing | UfsHostState::Online | UfsHostState::Draining
        ) && matches!(control.recovery_phase, RecoveryPhase::Idle)
    }

    pub(crate) fn allows_request_retry(&self) -> bool {
        matches!(
            self.state.lock().host_state,
            UfsHostState::Online | UfsHostState::Draining
        )
    }

    pub(crate) fn allows_request_submission(&self, device_command: bool) -> bool {
        match self.state.lock().host_state {
            UfsHostState::Initializing => device_command,
            UfsHostState::Online | UfsHostState::Draining => true,
            UfsHostState::Stopping | UfsHostState::Failed | UfsHostState::Stopped => false,
        }
    }

    pub(crate) fn mark_recovery_failed(&self, cause: RecoveryCause) {
        self.state.lock().fail(cause);
    }

    fn promote_to_online(&self) -> Result<()> {
        let mut control = self.state.lock();
        if control.host_state != UfsHostState::Initializing
            || !matches!(control.recovery_phase, RecoveryPhase::Idle)
        {
            return Err(EINVAL);
        }
        control.host_state = UfsHostState::Online;
        Ok(())
    }

    fn begin_removal(&self) -> bool {
        let mut control = self.state.lock();
        match control.host_state {
            UfsHostState::Initializing | UfsHostState::Online => {
                control.host_state = UfsHostState::Draining;
                true
            }
            UfsHostState::Failed => {
                control.host_state = UfsHostState::Stopping;
                true
            }
            UfsHostState::Draining | UfsHostState::Stopping | UfsHostState::Stopped => false,
        }
    }

    pub(crate) fn lock(&self) -> MutexGuard<'_, ()> {
        self.control_lock.lock()
    }

    pub(crate) fn begin_shutdown(&self) {
        let mut control = self.state.lock();
        control.host_state = UfsHostState::Stopping;
        control.pending_cause = None;
        if matches!(control.recovery_phase, RecoveryPhase::Requested(_)) {
            control.recovery_phase = RecoveryPhase::Idle;
        }
    }

    fn finish_shutdown(&self) {
        let mut control = self.state.lock();
        control.recovery_phase = RecoveryPhase::Idle;
        control.pending_cause = None;
        control.host_state = UfsHostState::Stopped;
    }
}

/// Host-owned recovery executor retained by asynchronous recovery work.
#[pin_data]
pub(crate) struct UfsRecovery {
    // Drop the dedicated queue before the resources used by its callback.
    // Host shutdown flushes the embedded work before this object is released.
    recovery_queue: OwnedQueue,
    pub(crate) control: Arc<UfsHostControl>,
    pub(crate) queue: Arc<UfsQueue>,
    pub(crate) resources: Arc<HostResources>,
    pub(crate) reg: Arc<UfsReg>,
    pub(crate) dma: Arc<UfsDma>,
    pub(crate) uic: Arc<UfsUic>,
    pub(crate) task_management: Arc<TaskManagement>,
    device_info: Arc<Mutex<UfsDevInfo>>,
    #[pin]
    pub(crate) recovery_requests: Mutex<KVec<RecoveryRequest>>,
    #[pin]
    recovery_work: Work<UfsRecovery>,
}

impl_has_work! {
    impl HasWork<Self> for UfsRecovery { self.recovery_work }
}

impl UfsRecovery {
    fn new(
        control: Arc<UfsHostControl>,
        queue: Arc<UfsQueue>,
        resources: Arc<HostResources>,
        reg: Arc<UfsReg>,
        dma: Arc<UfsDma>,
        uic: Arc<UfsUic>,
        task_management: Arc<TaskManagement>,
        device_info: Arc<Mutex<UfsDevInfo>>,
    ) -> Result<Arc<Self>> {
        let recovery_requests =
            KVec::with_capacity(queue.tags.queue_depth() as usize, GFP_KERNEL)?;
        let recovery_queue = Queue::new_unbound()
            .max_active(1)
            .mem_reclaim()
            .build(c"rufs_eh")?;
        Arc::pin_init(
            try_pin_init!(Self {
                recovery_queue,
                control,
                queue,
                resources,
                reg,
                dma,
                uic,
                task_management,
                device_info,
                recovery_requests <- new_mutex!(recovery_requests),
                recovery_work <- new_work!("UfsRecovery::work"),
            }),
            GFP_KERNEL,
        )
    }

    pub(crate) fn require_recovery(
        self: &Arc<Self>,
        reason: &'static str,
        tag: usize,
    ) {
        self.request_recovery(RecoveryCause::driver(reason, None, tag));
    }

    pub(crate) fn require_timeout_recovery(self: &Arc<Self>, tag: usize) {
        self.request_recovery(RecoveryCause::timeout(tag));
    }

    pub(crate) fn require_controller_recovery(
        self: &Arc<Self>,
        events: UfsControllerEvents,
    ) {
        self.request_recovery(RecoveryCause::controller_event(events));
    }

    pub(crate) fn require_mcq_recovery(
        self: &Arc<Self>,
        reason: &'static str,
        queue_id: u32,
        context: usize,
    ) {
        self.request_recovery(RecoveryCause::driver(
            reason,
            Some(queue_id),
            context,
        ));
    }

    fn request_recovery(self: &Arc<Self>, cause: RecoveryCause) {
        let (accepted, schedule) = {
            let mut state = self.control.state.lock();
            state.request(cause)
        };

        if accepted {
            pr_err!(
                "[RUFS] ufs_host: recovery required reason={} queue={:?} tag={}\n",
                cause.name(),
                cause.source_queue(),
                cause.context(),
            );
        }
        if schedule {
            let _ = self.recovery_queue.enqueue(self.clone());
        }
    }

    pub(crate) fn flush_work(self: &Arc<Self>) {
        // SAFETY: This object was pin-initialized in an Arc and remains pinned
        // while this reference is alive.
        let work = unsafe { Pin::new_unchecked(&self.recovery_work) };
        work.flush();
    }

    pub(crate) fn stop_controller(&self) -> Result<DmaAccessEnded> {
        self.reg.disable_interrupts();
        self.reg.clear_all_interrupts();
        self.reg.disable_run_stop();
        if self.reg.ctrl_enabled() {
            self.reg.ctrl_disable();
            self.reg.wait_for_ctrl_disable(10, 10)?;
        }
        Ok(DmaAccessEnded)
    }

    pub(crate) fn reset_controller(&self, cause: RecoveryCause) -> ControllerResetResult {
        let dma_ended = match self.stop_controller() {
            Ok(dma_ended) => dma_ended,
            Err(stop_error) => {
                return ControllerResetResult::UnsafeStop {
                    reset_error: None,
                    stop_error,
                }
            }
        };

        if cause.requires_device_reset() && !self.resources.variant().has_device_reset() {
            return ControllerResetResult::Stopped {
                dma_ended,
                error: EOPNOTSUPP,
            };
        }

        let result = (|| {
            let variant = self.resources.variant();
            enable_hba_controller(&self.resources, &self.reg)?;

            let mut retries = LINK_STARTUP_RETRIES;
            loop {
                match start_link(&self.resources, &self.reg, &self.uic)? {
                    true => break,
                    false if retries > 0 => {
                        pr_warn!(
                            "[RUFS] ufs_host: retry degraded recovery link, retries_left={}\n",
                            retries,
                        );
                        retries -= 1;
                        let _dma_ended = self.stop_controller()?;
                        enable_hba_controller(&self.resources, &self.reg)?;
                    }
                    false => return Err(EIO),
                }
            }

            // Restore common descriptor state and the active transfer backend
            // before accepting transfer interrupts again.
            self.dma.make_hba_operational()?;
            let recovery_transfer = self.queue.prepare_recovery_transfer(dma_ended)?;
            self.task_management.reset_after_controller_reset()?;
            let (recovery_transfer, _) =
                recovery_transfer.execute_device_command(UfsDevCmd::Nop)?;
            let recovery_transfer = UfsDev::complete_recovery_dev_init(recovery_transfer)?;
            let recovery_transfer = UfsDev::validate_recovery_params(
                recovery_transfer,
                &self.device_info,
            )?;

            self.restore_power_mode(variant)?;
            // RUFS does not currently enable any volatile UFS feature state.
            // Restore driver-owned feature flags here before the recovery
            // worker returns the recovery phase to Idle and opens the normal
            // transfer completion path.
            Ok(recovery_transfer.finish())
        })();

        match result {
            Ok(dma_ended) => {
                let Some(events) = self.reg.take_pending_controller_events() else {
                    return ControllerResetResult::Restored(dma_ended);
                };
                if !events.requires_recovery() {
                    pr_warn!(
                        "rufs: nonfatal controller event observed during restoration status=0x{:x}\n",
                        events.interrupt_status,
                    );
                    return ControllerResetResult::Restored(dma_ended);
                }
                let unstable = cause.merge(RecoveryCause::controller_event(events));
                pr_err!(
                    "rufs: controller event remained pending after restoration status=0x{:x}\n",
                    events.interrupt_status,
                );
                match self.stop_controller() {
                    Ok(stopped) => ControllerResetResult::Unstable {
                        dma_ended: stopped,
                        cause: unstable,
                    },
                    Err(stop_error) => ControllerResetResult::UnsafeStop {
                        reset_error: Some(EIO),
                        stop_error,
                    },
                }
            }
            Err(error) => match self.stop_controller() {
                Ok(dma_ended) => ControllerResetResult::Stopped { dma_ended, error },
                Err(stop_error) => ControllerResetResult::UnsafeStop {
                    reset_error: Some(error),
                    stop_error,
                },
            },
        }
    }

    fn restore_power_mode(&self, variant: &dyn UfsVariantOps) -> Result<()> {
        let mode = variant.constrain_power_mode(self.uic.max_power_mode()?)?;
        variant.power_mode_notify(&self.reg, &self.uic, mode, NotifyPhase::Pre)?;
        self.uic.change_power_mode(mode)?;
        variant.power_mode_notify(&self.reg, &self.uic, mode, NotifyPhase::Post)
    }
}

impl WorkItem for UfsRecovery {
    type Pointer = Arc<Self>;

    fn run(this: Arc<Self>) {
        UfsRecovery::run_recovery(this);
    }
}

#[pin_data(PinnedDrop)]
pub(crate) struct UfsHost<'a> {
    resources: Arc<HostResources>,
    reg: Arc<UfsReg>,
    irq: Arc<UfsIrq<'a>>,
    uic: Arc<UfsUic>,
    queue: Arc<UfsQueue>,
    control: Arc<UfsHostControl>,
    recovery: Arc<UfsRecovery>,
    dev: Arc<UfsDev>,

    #[pin]
    luns: Mutex<KVec<Arc<UfsLu>>>,

}

impl<'a> UfsHost<'a> {
    pub(crate) fn new(
        resources: Arc<HostResources>,
        uic_irq: irq::IrqRequest<'a>,
        queue_irq: irq::IrqRequest<'a>,
        tm_irq: irq::IrqRequest<'a>,
        error_irq: irq::IrqRequest<'a>,
    ) -> impl PinInit<Self, Error> + 'a {
        pin_init_scope(move || {
            let reg = UfsReg::new(resources.clone())?;
            resources.variant().initialize(&reg)?;

            let cleanup_resources = resources.clone();
            let cleanup_reg = reg.clone();
            let init_guard = ScopeGuard::new(move || {
                stop_hba_controller(&cleanup_reg);
                cleanup_resources.variant().shutdown(&cleanup_reg);
            });

            let transfer_config = UfsTransferConfig::new(&reg)?;
            let dma = UfsDma::new(
                resources.device(),
                reg.clone(),
                transfer_config.queue_depth(),
            )?;

            reg.clear_all_interrupts();
            reg.disable_interrupts();

            let irq = UfsIrq::new()?;
            let uic = UfsUic::new(reg.clone())?;
            let interrupt_policy = match transfer_config {
                UfsTransferConfig::Sdb { .. } => UfsInterruptPolicy::EagerAck,
                UfsTransferConfig::Mcq(_) => UfsInterruptPolicy::ThreadedAck,
            };

            if reg.ctrl_enabled() {
                stop_hba_controller(&reg);
            }

            enable_hba_controller(&resources, &reg)?;

            /* ufshcd_link_startup() */
            irq.request_uic_irq(uic_irq, reg.clone(), uic.clone(), interrupt_policy)?;
            let mut retries = LINK_STARTUP_RETRIES;
            loop {
                match start_link(&resources, &reg, &uic)? {
                    true => break,
                    false if retries > 0 => {
                        pr_warn!(
                            "[RUFS] ufs_host: retry degraded link, retries_left={}\n",
                            retries,
                        );
                        retries -= 1;
                        stop_hba_controller(&reg);
                        enable_hba_controller(&resources, &reg)?;
                    }
                    false => return Err(EIO),
                }
            }
            dma.make_hba_operational()?;
            let task_management = TaskManagement::new(reg.clone(), dma.clone())?;

            let ufs_queue = UfsQueue::new(
                transfer_config,
                reg.clone(),
                dma.clone(),
            )?;
            let device_info =
                Arc::pin_init(new_mutex!(UfsDevInfo::default()), GFP_KERNEL)?;
            let control = UfsHostControl::new()?;
            let recovery = UfsRecovery::new(
                control.clone(),
                ufs_queue.clone(),
                resources.clone(),
                reg.clone(),
                dma.clone(),
                uic.clone(),
                task_management.clone(),
                device_info.clone(),
            )?;
            let dev = UfsDev::new(
                ufs_queue.clone(),
                control.clone(),
                recovery.clone(),
                device_info,
            )?;
            let irq_task_management = task_management.clone();
            let host = try_pin_init!(Self {
                resources,
                reg,
                irq,
                uic,
                queue: ufs_queue,
                control,
                recovery,
                dev,
                luns <- new_mutex!(KVec::new()),
            })
            .pin_chain(move |host| {
                init_guard.dismiss();

                /* ufshcd_verify_dev_init */
                host.irq.request_queue_irq(
                    queue_irq,
                    host.reg.clone(),
                    host.queue.clone(),
                    host.control.clone(),
                    host.recovery.clone(),
                    transfer_config,
                    interrupt_policy,
                )?;
                host.irq.request_tm_irq(
                    tm_irq,
                    host.reg.clone(),
                    irq_task_management,
                    interrupt_policy,
                )?;
                host.irq.request_error_irq(
                    error_irq,
                    host.reg.clone(),
                    host.queue.clone(),
                    host.control.clone(),
                    host.recovery.clone(),
                    interrupt_policy,
                )?;
                // Transfer and backend completion interrupts must not become
                // visible before their handler owns a live queue.
                host.queue.enable_interrupts();
                host.dev.verify_dev_init()?;
                host.dev.complete_dev_init()?;
                host.dev.device_params_init()?;
                if let Err(e) = host.configure_power_mode() {
                    pr_warn!("rufs: power mode configuration failed: {}\n", e.to_errno(),);
                }
                // Publishing a disk may immediately start partition-scan I/O.
                // Make Host recovery available before any LU queue becomes
                // visible to the block layer.
                host.control.promote_to_online()?;
                host.alloc_luns()?;
                Ok(())
            });

            Ok(host)
        })
    }

    fn configure_power_mode(&self) -> Result<()> {
        let variant = self.resources.variant();
        let mode = variant.constrain_power_mode(self.uic.max_power_mode()?)?;

        variant.power_mode_notify(&self.reg, &self.uic, mode, NotifyPhase::Pre)?;
        self.uic.change_power_mode(mode)?;
        variant.power_mode_notify(&self.reg, &self.uic, mode, NotifyPhase::Post)
    }

    fn alloc_luns(&self) -> Result<()> {
        let num_lu = self.dev.num_lu();
        let mut luns = self.luns.lock();
        let mut lun = 0;

        while lun < num_lu {
            let lun_id = u8::try_from(lun).map_err(|_| EOVERFLOW)?;
            let desc = self.dev.lu_info(lun)?;

            if !desc.enabled() {
                lun = lun.checked_add(1).ok_or(EOVERFLOW)?;
                continue;
            }

            let geometry = UfsLuGeometry::from_logical_block_shift(
                desc.logical_block_shift(),
                desc.logical_block_count(),
            )?;
            let queue_depth = match desc.queue_depth() {
                0 => self.queue.tags.queue_depth(),
                depth => core::cmp::min(depth as u32, self.queue.tags.queue_depth()),
            };
            let lu = UfsLu::new(
                self.queue.clone(),
                self.control.clone(),
                self.recovery.clone(),
                lun_id,
                geometry,
                queue_depth,
            )?;
            lu.init_disk()?;

            pr_info!(
                "rufs: LU {} capacity={} block_size={} queue_depth={}\n",
                lun,
                geometry.capacity_blocks(),
                geometry.logical_block_size(),
                queue_depth,
            );

            luns.push(lu, GFP_KERNEL)?;
            lun = lun.checked_add(1).ok_or(EOVERFLOW)?;
        }

        Ok(())
    }

    pub(crate) fn request_mcq_queue_irqs<F>(&self, request: F) -> Result<()>
    where
        F: FnMut() -> Result<irq::IrqRequest<'a>>,
    {
        self.irq
            .request_mcq_queue_irqs(
                self.queue.clone(),
                self.control.clone(),
                self.recovery.clone(),
                self.queue.interrupt_queues(),
                request,
            )
    }

    pub(crate) fn shutdown(&self) {
        if !self.control.begin_removal() {
            return;
        }

        // Removing a disk may submit final filesystem writeback. Keep the
        // request queues and completion path operational until every disk has
        // been marked dead and its final I/O has completed.
        self.remove_luns();

        self.control.begin_shutdown();
        self.recovery.flush_work();
        let _control = self.control.lock();
        // Recovery has released any quiesce level it acquired. Let scheduled
        // completion callbacks and rejection-only requeues settle before
        // establishing shutdown's final dispatch boundary.
        self.queue.wait_completed_requests();
        self.queue.tags.quiesce();
        if let Err(e) = read_poll_timeout(
            || Ok(self.queue.busy_requests()),
            |active| *active == 0,
            Delta::from_millis(SHUTDOWN_DRAIN_INTERVAL_MS),
            Delta::from_secs(SHUTDOWN_DRAIN_TIMEOUT_SECS),
        ) {
            pr_err!(
                "[RUFS] ufs_host: timed out draining {} commands errno={}\n",
                self.queue.busy_requests(),
                e.to_errno(),
            );
        }
        self.queue.wait_completed_requests();

        self.reg.disable_interrupts();
        self.irq.shutdown();
        let stopped = self.recovery.stop_controller();
        self.resources.variant().shutdown(&self.reg);
        let dma_ended = match stopped {
            Ok(dma_ended) => dma_ended,
            Err(error) => {
                pr_err!(
                    "[RUFS] ufs_host: final controller stop could not be established errno={}; retaining Host resources\n",
                    error.to_errno(),
                );
                // The controller may still hold descriptor addresses. Keep
                // the complete shared Host graph, including DMA memory, tag
                // set, and recovery-owned requests, alive permanently rather
                // than allow a late DMA into reclaimed memory.
                core::mem::forget(self.recovery.clone());
                return;
            }
        };

        let mut requests = self.recovery.recovery_requests.lock();
        if let Err(error) = self.queue.end_recovery_requests(
            &mut requests,
            &dma_ended,
            bindings::BLK_STS_IOERR,
        ) {
            pr_err!(
                "[RUFS] ufs_host: final recovery request cleanup failed errno={}; retaining Host resources\n",
                error.to_errno(),
            );
            core::mem::forget(self.recovery.clone());
            return;
        }
        drop(requests);

        // A recovery claim may itself have failed after moving only a prefix
        // of the published requests into `recovery_requests`. With DMA now
        // proven stopped, collect any request still represented only by the
        // shared tag map and retire it under the same proof.
        let mut requests = match self.queue.claim_recovery_requests(&self.recovery) {
            Ok(requests) => requests,
            Err(error) => {
                pr_err!(
                    "[RUFS] ufs_host: final tagged request claim failed errno={}; retaining Host resources\n",
                    error.to_errno(),
                );
                core::mem::forget(self.recovery.clone());
                return;
            }
        };
        if let Err(error) = self.queue.end_recovery_requests(
            &mut requests,
            &dma_ended,
            bindings::BLK_STS_IOERR,
        ) {
            pr_err!(
                "[RUFS] ufs_host: final tagged request cleanup failed errno={}; retaining Host resources\n",
                error.to_errno(),
            );
            core::mem::forget(self.recovery.clone());
            return;
        }
        drop(requests);
        self.control.finish_shutdown();
    }

    fn remove_luns(&self) {
        let mut luns = self.luns.lock();
        for lu in luns.iter() {
            lu.remove_disk();
        }
        luns.clear();
    }

}

#[pinned_drop]
impl PinnedDrop for UfsHost<'_> {
    fn drop(self: Pin<&mut Self>) {
        self.shutdown();
    }
}
