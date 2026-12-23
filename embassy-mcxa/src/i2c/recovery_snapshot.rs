//! Temporary recovery diagnostics, readable over SWD without running the executor.
//!
//! `I2C_RECOVERY_SNAPSHOT` is 128 consecutive u32 words (512 bytes):
//! header: magic, version, sequence, active, skipped, base, source, length,
//! receive_queued, PARAM, MCFGR1, MCFGR3, stage, latest_wait_slot, sample_words,
//! time_available.
//! Sources: 1=blocking STOP, 2=RX DMA drop/error, 3=TX DMA drop/error,
//! 4=interrupt-only drop. Stages: 1=entry, 2=DMA retired, 3=STOP queued,
//! 4=waiting for STOP, 5=STOP wait exited (possibly on error), 6=cleanup returned.
//!
//! Seven 16-word samples follow: entry, DMA retired, STOP queued, first wait,
//! two alternating latest waits, and STOP wait exited (before flags/FIFOs clear).
//! Each sample: commit, elapsed_us, polls, MSR, MFSR, MCR, MIER, MDER,
//! DMA TCD address, CH_CSR, TCD_CSR, CH_ES, CITER, BITER, NBYTES, DMA/channel ID.
//! DMA/channel ID is (instance << 16) | channel; absent DMA has TCD address zero.
//! CITER can reload at completion; interpret it together with DONE and ACTIVE.
//! Registers are read sequentially, not atomically. Commit zero or odd means
//! incomplete; a nonzero even commit marks a complete sample. The alternate
//! wait slot preserves the preceding sample if halted during an update.
//! Time is relative to entry, saturates at u32::MAX microseconds, and is only
//! available with a HAL time driver. Polls saturate independently of sampling.
//! Records are not retained across reset. Overlapping captures are skipped,
//! counted in the header, and never block the peripheral owner.

use core::sync::atomic::{AtomicU32, Ordering};

const POLL_STRIDE: u16 = 1024;

#[derive(Clone, Copy)]
#[repr(u32)]
pub(crate) enum Source {
    BlockingStop = 1,
    RxDma = 2,
    TxDma = 3,
    InterruptDrop = 4,
}

#[derive(Clone, Copy)]
#[repr(u32)]
pub(crate) enum Stage {
    Entry = 1,
    DmaRetired = 2,
    StopQueued = 3,
    WaitingStop = 4,
    StopWaitExited = 5,
}

pub(crate) struct Metadata {
    pub base: u32,
    pub source: Source,
    pub length: u32,
    pub receive_queued: u32,
    pub param: u32,
    pub mcfgr1: u32,
    pub mcfgr3: u32,
    pub time_available: bool,
}

#[repr(C)]
struct Sample {
    commit: AtomicU32,
    elapsed_us: AtomicU32,
    polls: AtomicU32,
    registers: [AtomicU32; 13],
}

impl Sample {
    const fn new() -> Self {
        Self {
            commit: AtomicU32::new(0),
            elapsed_us: AtomicU32::new(0),
            polls: AtomicU32::new(0),
            registers: [const { AtomicU32::new(0) }; 13],
        }
    }

    fn write(&self, elapsed_us: u32, polls: u32, i2c: [u32; 5], dma: [u32; 8]) {
        let writing = self.commit.load(Ordering::Relaxed).wrapping_add(1) | 1;
        self.commit.swap(writing, Ordering::AcqRel);
        self.elapsed_us.store(elapsed_us, Ordering::Relaxed);
        self.polls.store(polls, Ordering::Relaxed);
        for (dest, value) in self.registers.iter().zip(i2c.into_iter().chain(dma)) {
            dest.store(value, Ordering::Relaxed);
        }
        self.commit.store(writing.wrapping_add(1).max(2), Ordering::Release);
    }
}

#[repr(C)]
pub(crate) struct Snapshot {
    magic: u32,
    version: u32,
    sequence: AtomicU32,
    active: AtomicU32,
    skipped: AtomicU32,
    base: AtomicU32,
    source: AtomicU32,
    length: AtomicU32,
    receive_queued: AtomicU32,
    param: AtomicU32,
    mcfgr1: AtomicU32,
    mcfgr3: AtomicU32,
    stage: AtomicU32,
    latest_wait_slot: AtomicU32,
    sample_words: u32,
    time_available: AtomicU32,
    samples: [Sample; 7],
}

#[used]
#[unsafe(no_mangle)]
pub(crate) static I2C_RECOVERY_SNAPSHOT: Snapshot = Snapshot::new();

impl Snapshot {
    const fn new() -> Self {
        Self {
            magic: 0x49324353,
            version: 1,
            sequence: AtomicU32::new(0),
            active: AtomicU32::new(0),
            skipped: AtomicU32::new(0),
            base: AtomicU32::new(0),
            source: AtomicU32::new(0),
            length: AtomicU32::new(0),
            receive_queued: AtomicU32::new(0),
            param: AtomicU32::new(0),
            mcfgr1: AtomicU32::new(0),
            mcfgr3: AtomicU32::new(0),
            stage: AtomicU32::new(0),
            latest_wait_slot: AtomicU32::new(u32::MAX),
            sample_words: 16,
            time_available: AtomicU32::new(0),
            samples: [const { Sample::new() }; 7],
        }
    }

    pub(crate) fn begin(&self, metadata: Metadata, now_us: u64) -> Option<Capture<'_>> {
        if self
            .active
            .compare_exchange(0, 1, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            self.skipped.fetch_add(1, Ordering::Relaxed);
            return None;
        }
        self.stage.store(0, Ordering::Release);
        self.sequence.fetch_add(1, Ordering::Relaxed);
        for sample in &self.samples {
            sample.commit.store(0, Ordering::Relaxed);
        }
        self.base.store(metadata.base, Ordering::Relaxed);
        self.source.store(metadata.source as u32, Ordering::Relaxed);
        self.length.store(metadata.length, Ordering::Relaxed);
        self.receive_queued.store(metadata.receive_queued, Ordering::Relaxed);
        self.param.store(metadata.param, Ordering::Relaxed);
        self.mcfgr1.store(metadata.mcfgr1, Ordering::Relaxed);
        self.mcfgr3.store(metadata.mcfgr3, Ordering::Relaxed);
        self.latest_wait_slot.store(u32::MAX, Ordering::Relaxed);
        self.time_available
            .store(u32::from(metadata.time_available), Ordering::Relaxed);
        Some(Capture {
            snapshot: self,
            start_us: now_us,
            polls: 0,
            until_sample: 0,
        })
    }
}

pub(crate) struct Capture<'a> {
    snapshot: &'a Snapshot,
    start_us: u64,
    polls: u32,
    until_sample: u16,
}

impl Capture<'_> {
    pub(crate) fn poll(&mut self) -> bool {
        self.polls = self.polls.saturating_add(1);
        let sample = self.until_sample == 0;
        self.until_sample = if sample { POLL_STRIDE - 1 } else { self.until_sample - 1 };
        sample
    }

    pub(crate) fn record(&mut self, stage: Stage, now_us: u64, i2c: [u32; 5], dma: [u32; 8]) {
        let elapsed_us = now_us.saturating_sub(self.start_us).min(u64::from(u32::MAX)) as u32;
        let [entry, retired, queued, first_wait, wait_a, wait_b, exited] = &self.snapshot.samples;
        let sample = match stage {
            Stage::Entry => entry,
            Stage::DmaRetired => retired,
            Stage::StopQueued => queued,
            Stage::WaitingStop => {
                if first_wait.commit.load(Ordering::Acquire) == 0 {
                    first_wait.write(elapsed_us, self.polls, i2c, dma);
                }
                let slot = if self.snapshot.latest_wait_slot.load(Ordering::Relaxed) == 4 {
                    5
                } else {
                    4
                };
                let sample = if slot == 4 { wait_a } else { wait_b };
                sample.write(elapsed_us, self.polls, i2c, dma);
                self.snapshot.latest_wait_slot.store(slot, Ordering::Release);
                self.snapshot.stage.store(stage as u32, Ordering::Release);
                return;
            }
            Stage::StopWaitExited => exited,
        };
        sample.write(elapsed_us, self.polls, i2c, dma);
        self.snapshot.stage.store(stage as u32, Ordering::Release);
    }

    pub(crate) fn finish(&self) {
        self.snapshot.stage.store(6, Ordering::Release);
    }
}

impl Drop for Capture<'_> {
    fn drop(&mut self) {
        self.snapshot.active.store(0, Ordering::Release);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn metadata() -> Metadata {
        Metadata {
            base: 0x4009b000,
            source: Source::RxDma,
            length: 32,
            receive_queued: 32,
            param: 0x202,
            mcfgr1: 1,
            mcfgr3: 0,
            time_available: true,
        }
    }

    #[test]
    fn keeps_entry_first_wait_and_previous_wait_while_latest_is_incomplete() {
        let snapshot = Snapshot::new();
        let mut capture = snapshot.begin(metadata(), 100).unwrap();
        capture.record(Stage::Entry, 101, [1; 5], [2; 8]);
        capture.record(Stage::WaitingStop, 110, [3; 5], [4; 8]);
        capture.record(Stage::WaitingStop, 120, [5; 5], [6; 8]);
        let [entry, _, _, first, previous, latest, _] = &snapshot.samples;
        assert_eq!(entry.registers.first().unwrap().load(Ordering::Acquire), 1);
        assert_eq!(first.registers.first().unwrap().load(Ordering::Acquire), 3);
        assert_eq!(previous.registers.first().unwrap().load(Ordering::Acquire), 3);
        assert_eq!(latest.registers.first().unwrap().load(Ordering::Acquire), 5);
        assert_eq!(latest.elapsed_us.load(Ordering::Acquire), 20);
        assert_eq!(snapshot.latest_wait_slot.load(Ordering::Acquire), 5);
        latest.commit.store(3, Ordering::Release);
        assert_eq!(previous.commit.load(Ordering::Acquire) & 1, 0);
        assert_ne!(previous.commit.load(Ordering::Acquire), 0);
        assert_eq!(core::mem::size_of::<Snapshot>(), 512);
    }

    #[test]
    fn skips_overlapping_capture_and_invalidates_old_samples_on_next_capture() {
        let snapshot = Snapshot::new();
        let mut capture = snapshot.begin(metadata(), 100).unwrap();
        capture.record(Stage::StopQueued, 102, [1; 5], [0; 8]);
        assert!(snapshot.begin(metadata(), 103).is_none());
        assert_eq!(snapshot.skipped.load(Ordering::Acquire), 1);
        assert_eq!(snapshot.base.load(Ordering::Acquire), 0x4009b000);
        capture.finish();
        drop(capture);
        assert_eq!(snapshot.stage.load(Ordering::Acquire), 6);
        assert_eq!(snapshot.active.load(Ordering::Acquire), 0);
        let _next = snapshot.begin(metadata(), 200).unwrap();
        assert_eq!(snapshot.sequence.load(Ordering::Acquire), 2);
        assert!(
            snapshot
                .samples
                .iter()
                .all(|sample| sample.commit.load(Ordering::Acquire) == 0)
        );
    }

    #[test]
    fn sampling_continues_after_poll_count_saturates() {
        let snapshot = Snapshot::new();
        let mut capture = snapshot.begin(metadata(), 0).unwrap();
        assert!(capture.poll());
        for _ in 1..POLL_STRIDE {
            assert!(!capture.poll());
        }
        assert!(capture.poll());
        capture.polls = u32::MAX;
        assert_eq!((0..POLL_STRIDE).filter(|_| capture.poll()).count(), 1);
        capture.record(Stage::WaitingStop, u64::MAX, [0; 5], [0; 8]);
        let [_, _, _, first, _, _, _] = &snapshot.samples;
        assert_eq!(first.polls.load(Ordering::Acquire), u32::MAX);
        assert_eq!(first.elapsed_us.load(Ordering::Acquire), u32::MAX);
    }
}
