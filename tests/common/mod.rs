//! Shared test helpers: an error handler that records the `FdmError` values.

#![allow(dead_code)]

use std::sync::{Mutex, MutexGuard, PoisonError};

use avian_fdm::prelude::FdmError;
use bevy::ecs::error::{match_severity, BevyError, ErrorContext, Severity};

static ERRORS: Mutex<Vec<(FdmError, Severity)>> = Mutex::new(Vec::new());
static SERIAL: Mutex<()> = Mutex::new(());

/// Error handler for `App::set_error_handler`. It records each `FdmError`.
/// It sends all other errors to the default handler.
pub fn record(error: BevyError, ctx: ErrorContext) {
    match error.downcast_ref::<FdmError>() {
        Some(fdm_error) => ERRORS
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .push((fdm_error.clone(), error.severity())),
        None => match_severity(error, ctx),
    }
}

/// Locks the store of recorded errors and clears it. The tests of one binary
/// run in parallel, and two apps can have the same entity IDs. Hold the guard
/// for the whole test.
pub fn serial() -> MutexGuard<'static, ()> {
    let guard = SERIAL.lock().unwrap_or_else(PoisonError::into_inner);
    ERRORS
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .clear();
    guard
}

/// Takes all recorded errors out of the store.
pub fn take_errors() -> Vec<(FdmError, Severity)> {
    std::mem::take(&mut *ERRORS.lock().unwrap_or_else(PoisonError::into_inner))
}
