use core::cell::RefCell;
use core::task::Waker;

#[derive(Clone, Copy, Debug, PartialEq, Eq, defmt::Format)]
struct WakerId {
    data: usize,
    vtable: usize,
}

impl WakerId {
    fn of(waker: &Waker) -> Self {
        Self {
            data: waker.data() as usize,
            vtable: waker.vtable() as *const _ as usize,
        }
    }
}

#[derive(Clone, Copy, Debug, defmt::Format)]
pub struct TickerSchedule {
    at_ticks: u64,
    deadline_ticks: u64,
    period_ticks: u64,
    ticker: usize,
    waker: WakerId,
}

#[derive(Clone, Copy, Debug, defmt::Format)]
pub struct TimerWake {
    at_ticks: u64,
    deadline_ticks: u64,
    waker: WakerId,
}

#[derive(Clone, Copy, Debug, defmt::Format)]
pub struct Snapshot {
    schedule: Option<TickerSchedule>,
    first_wake: Option<TimerWake>,
    evicted: u32,
    dropped: u32,
}

struct Entry {
    waker: WakerId,
    last_seen: u64,
    schedule: Option<TickerSchedule>,
    watching_since: Option<u64>,
    first_wake: Option<TimerWake>,
}

struct Trace {
    entries: [Option<Entry>; 8],
    evicted: u32,
    dropped: u32,
}

impl Trace {
    const fn new() -> Self {
        Self {
            entries: [const { None }; 8],
            evicted: 0,
            dropped: 0,
        }
    }

    fn entry(&mut self, waker: WakerId, at: u64) -> Option<&mut Entry> {
        let index = self
            .entries
            .iter()
            .position(|entry| entry.as_ref().is_some_and(|entry| entry.waker == waker))
            .or_else(|| self.entries.iter().position(Option::is_none))
            .or_else(|| {
                self.entries
                    .iter()
                    .enumerate()
                    .filter_map(|(index, entry)| {
                        entry
                            .as_ref()
                            .filter(|entry| entry.watching_since.is_none())
                            .map(|entry| (index, entry.last_seen))
                    })
                    .min_by_key(|(_, at)| *at)
                    .map(|(index, _)| index)
            });
        let Some(slot) = index.and_then(|index| self.entries.get_mut(index)) else {
            self.dropped = self.dropped.wrapping_add(1);
            return None;
        };
        if !slot.as_ref().is_some_and(|entry| entry.waker == waker) {
            if slot.is_some() {
                self.evicted = self.evicted.wrapping_add(1);
            }
            *slot = Some(Entry {
                waker,
                last_seen: at,
                schedule: None,
                watching_since: None,
                first_wake: None,
            });
        }
        slot.as_mut()
    }

    fn record_schedule(&mut self, schedule: TickerSchedule) {
        if let Some(entry) = self.entry(schedule.waker, schedule.at_ticks) {
            entry.last_seen = schedule.at_ticks;
            entry.schedule = Some(schedule);
        }
    }

    fn record_wake(&mut self, wake: TimerWake) {
        if let Some(entry) = self
            .entries
            .iter_mut()
            .flatten()
            .find(|entry| entry.waker == wake.waker && entry.watching_since.is_some() && entry.first_wake.is_none())
        {
            entry.first_wake = Some(wake);
        }
    }
}

static TRACE: critical_section::Mutex<RefCell<Trace>> = critical_section::Mutex::new(RefCell::new(Trace::new()));

pub(crate) fn record_ticker(at_ticks: u64, deadline_ticks: u64, period_ticks: u64, ticker: usize, waker: &Waker) {
    let schedule = TickerSchedule {
        at_ticks,
        deadline_ticks,
        period_ticks,
        ticker,
        waker: WakerId::of(waker),
    };
    critical_section::with(|cs| TRACE.borrow(cs).borrow_mut().record_schedule(schedule));
}

pub fn record_timer_wake(at_ticks: u64, deadline_ticks: u64, waker: &Waker) {
    let wake = TimerWake {
        at_ticks,
        deadline_ticks,
        waker: WakerId::of(waker),
    };
    critical_section::with(|cs| TRACE.borrow(cs).borrow_mut().record_wake(wake));
}

#[derive(Debug)]
pub struct Guard {
    waker: WakerId,
    at_ticks: u64,
    schedule: Option<TickerSchedule>,
}

impl Guard {
    pub fn begin(waker: &Waker, at_ticks: u64) -> Self {
        let waker = WakerId::of(waker);
        let schedule = critical_section::with(|cs| {
            let mut trace = TRACE.borrow(cs).borrow_mut();
            let entry = trace.entry(waker, at_ticks)?;
            entry.watching_since = Some(at_ticks);
            entry.first_wake = None;
            entry.schedule
        });
        Self {
            waker,
            at_ticks,
            schedule,
        }
    }

    pub fn snapshot(&self) -> Snapshot {
        critical_section::with(|cs| {
            let trace = TRACE.borrow(cs).borrow();
            let first_wake = trace
                .entries
                .iter()
                .flatten()
                .find(|entry| entry.waker == self.waker && entry.watching_since == Some(self.at_ticks))
                .and_then(|entry| entry.first_wake);
            Snapshot {
                schedule: self.schedule,
                first_wake,
                evicted: trace.evicted,
                dropped: trace.dropped,
            }
        })
    }
}

impl Drop for Guard {
    fn drop(&mut self) {
        critical_section::with(|cs| {
            if let Some(entry) = TRACE
                .borrow(cs)
                .borrow_mut()
                .entries
                .iter_mut()
                .flatten()
                .find(|entry| entry.waker == self.waker && entry.watching_since == Some(self.at_ticks))
            {
                entry.watching_since = None;
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trace_keeps_ticker_identity_and_first_wake_for_the_watched_task() {
        let mut trace = Trace::new();
        let waker = WakerId { data: 1, vtable: 2 };
        let schedule = TickerSchedule {
            at_ticks: 100,
            deadline_ticks: 500,
            period_ticks: 500,
            ticker: 3,
            waker,
        };
        trace.record_schedule(schedule);
        trace.entry(waker, 200).unwrap().watching_since = Some(200);
        trace.record_wake(TimerWake {
            at_ticks: 501,
            deadline_ticks: 500,
            waker: WakerId { data: 9, vtable: 2 },
        });
        assert!(trace.entry(waker, 200).unwrap().first_wake.is_none());
        for at_ticks in [502, 600] {
            trace.record_wake(TimerWake {
                at_ticks,
                deadline_ticks: 500,
                waker,
            });
        }
        let entry = trace.entry(waker, 200).unwrap();
        assert_eq!(entry.schedule.unwrap().ticker, 3);
        assert_eq!(entry.first_wake.unwrap().at_ticks, 502);
    }

    #[test]
    fn trace_does_not_evict_active_observations_when_capacity_is_exhausted() {
        let mut trace = Trace::new();
        for data in 0..8 {
            trace.entry(WakerId { data, vtable: 1 }, 100).unwrap().watching_since = Some(100);
        }
        assert!(trace.entry(WakerId { data: 9, vtable: 1 }, 200).is_none());
        assert_eq!(trace.dropped, 1);
        assert_eq!(trace.evicted, 0);
    }

    #[test]
    fn dropping_the_guard_stops_capture_and_rearming_clears_the_previous_wake() {
        let waker = Waker::noop();
        record_ticker(100, 500, 500, 3, waker);
        let guard = Guard::begin(waker, 200);
        record_timer_wake(501, 500, waker);
        assert_eq!(guard.snapshot().first_wake.unwrap().at_ticks, 501);
        drop(guard);
        critical_section::with(|cs| {
            let trace = TRACE.borrow(cs).borrow();
            let entry = trace
                .entries
                .iter()
                .flatten()
                .find(|entry| entry.waker == WakerId::of(waker))
                .unwrap();
            assert!(entry.watching_since.is_none());
        });
        record_timer_wake(600, 500, waker);

        let guard = Guard::begin(waker, 700);
        assert!(guard.snapshot().first_wake.is_none());
        assert_eq!(guard.snapshot().schedule.unwrap().deadline_ticks, 500);
    }
}
