//! USB transport: device enumeration and open, interface claim, vendor
//! control transfers and queued bulk IN/OUT with a pool of in-flight
//! transfers.
//!
//! At sustained multi-megasample rates a single bulk transfer at a time is
//! not enough: the host controller must always hold several pending IN
//! requests so the device FIFO never backs up between completions.
//! [`BulkIn`] keeps a ring of transfers in flight and recycles completed
//! buffers back into the ring; [`BulkOut`] keeps a pool of reusable
//! buffers and bounds the number of in-flight OUT transfers.

use crate::Error;
use nusb::transfer::{
    Control, ControlType, Queue, Recipient, RequestBuffer, TransferError,
};
use std::future::Future;
use std::pin::pin;
use std::sync::Arc;
use std::task::{Context, Poll, Wake, Waker};
use std::thread::{self, Thread};
use std::time::{Duration, Instant};

/// Ettus Research vendor ID.
pub const VID_ETTUS: u16 = 0x2500;
/// National Instruments vendor ID.
pub const VID_NI: u16 = 0x3923;
/// Cypress vendor ID (FX3 with no board identity programmed).
pub const VID_CYPRESS: u16 = 0x04B4;

/// B200 / B210.
pub const PID_B200: u16 = 0x0020;
/// B200mini.
pub const PID_B200MINI: u16 = 0x0021;
/// B205mini.
pub const PID_B205MINI: u16 = 0x0022;
/// B206mini.
pub const PID_B206MINI: u16 = 0x0023;
/// NI USRP-2900 (B200 equivalent).
pub const PID_NI_2900: u16 = 0x7813;
/// NI USRP-2901 (B210 equivalent).
pub const PID_NI_2901: u16 = 0x7814;
/// FX3 ROM bootloader.
pub const PID_FX3_ROM: u16 = 0x00F3;
/// FX3 second-stage bootloader with no board identity.
pub const PID_FX3_BOOT: u16 = 0x00F0;

/// Interface used for vendor control requests (no endpoints).
pub const IFACE_CONTROL: u8 = 0;
/// Interface carrying the sample data OUT endpoint.
pub const IFACE_DATA_OUT: u8 = 1;
/// Interface carrying the sample data IN endpoint.
pub const IFACE_DATA_IN: u8 = 2;
/// Interface carrying the FPGA settings-bus OUT endpoint.
pub const IFACE_CTRL_OUT: u8 = 3;
/// Interface carrying the FPGA settings-bus IN endpoint.
pub const IFACE_CTRL_IN: u8 = 4;

/// Sample data OUT (host to device) bulk endpoint.
pub const EP_DATA_OUT: u8 = 0x02;
/// Sample data IN (device to host) bulk endpoint.
pub const EP_DATA_IN: u8 = 0x86;
/// FPGA settings-bus command bulk endpoint.
pub const EP_CTRL_OUT: u8 = 0x04;
/// FPGA settings-bus response bulk endpoint.
pub const EP_CTRL_IN: u8 = 0x88;

/// Upper bound on the time [`BulkIn::flush`] spends discarding data.
pub const FLUSH_LIMIT: Duration = Duration::from_millis(500);

/// True for VID:PID pairs of a B2xx with its board identity programmed.
pub fn is_b2xx(vid: u16, pid: u16) -> bool {
    matches!(
        (vid, pid),
        (VID_ETTUS, PID_B200 | PID_B200MINI | PID_B205MINI | PID_B206MINI)
            | (VID_NI, PID_NI_2900 | PID_NI_2901)
    )
}

/// True for VID:PID pairs of a bare FX3 bootloader.
pub fn is_fx3_bootloader(vid: u16, pid: u16) -> bool {
    vid == VID_CYPRESS && matches!(pid, PID_FX3_ROM | PID_FX3_BOOT)
}

struct ThreadWaker(Thread);

impl Wake for ThreadWaker {
    fn wake(self: Arc<Self>) {
        self.0.unpark();
    }
    fn wake_by_ref(self: &Arc<Self>) {
        self.0.unpark();
    }
}

/// Drive a future to completion on the calling thread.
///
/// USB transfer futures are completed by the USB backend's own event
/// thread, so no async runtime is needed to wait for them; this parks the
/// calling thread until the future is ready. Safe to call from any thread,
/// including one that is running inside an async runtime (it blocks that
/// thread for the duration).
pub fn block_on<F: Future>(fut: F) -> F::Output {
    let mut fut = pin!(fut);
    let waker = Waker::from(Arc::new(ThreadWaker(thread::current())));
    let mut cx = Context::from_waker(&waker);
    loop {
        match fut.as_mut().poll(&mut cx) {
            Poll::Ready(out) => return out,
            Poll::Pending => thread::park(),
        }
    }
}

/// Drive a future on the calling thread until it completes or `timeout`
/// elapses. Returns `None` on timeout; the future is dropped in that case.
pub fn block_on_timeout<F: Future>(fut: F, timeout: Duration) -> Option<F::Output> {
    let deadline = Instant::now() + timeout;
    let mut fut = pin!(fut);
    let waker = Waker::from(Arc::new(ThreadWaker(thread::current())));
    let mut cx = Context::from_waker(&waker);
    loop {
        if let Poll::Ready(out) = fut.as_mut().poll(&mut cx) {
            return Some(out);
        }
        let now = Instant::now();
        if now >= deadline {
            return None;
        }
        thread::park_timeout(deadline - now);
    }
}

/// An opened USB device with its vendor-control interface claimed.
#[derive(Clone)]
pub struct UsbDevice {
    device: nusb::Device,
    control: nusb::Interface,
    speed: Option<nusb::Speed>,
}

impl UsbDevice {
    /// Open the device described by `info` and claim the control
    /// interface.
    pub fn open(info: &nusb::DeviceInfo) -> Result<Self, Error> {
        let device = info.open()?;
        let control = device.detach_and_claim_interface(IFACE_CONTROL)?;
        Ok(Self {
            device,
            control,
            speed: info.speed(),
        })
    }

    /// Negotiated bus speed, if the platform reports it.
    pub fn speed(&self) -> Option<nusb::Speed> {
        self.speed
    }

    /// True when the link runs at SuperSpeed or faster.
    pub fn is_superspeed(&self) -> bool {
        matches!(
            self.speed,
            Some(nusb::Speed::Super) | Some(nusb::Speed::SuperPlus)
        )
    }

    /// Claim another interface of the device.
    pub fn claim(&self, interface: u8) -> Result<nusb::Interface, Error> {
        Ok(self.device.detach_and_claim_interface(interface)?)
    }

    /// Vendor request, device to host. Returns the bytes received.
    pub fn vendor_in(
        &self,
        request: u8,
        value: u16,
        index: u16,
        length: usize,
        timeout: Duration,
    ) -> Result<Vec<u8>, Error> {
        let mut buf = vec![0u8; length];
        let n = self
            .control
            .control_in_blocking(
                Control {
                    control_type: ControlType::Vendor,
                    recipient: Recipient::Device,
                    request,
                    value,
                    index,
                },
                &mut buf,
                timeout,
            )
            .map_err(control_error)?;
        buf.truncate(n);
        Ok(buf)
    }

    /// Vendor request, host to device. Returns the bytes sent.
    pub fn vendor_out(
        &self,
        request: u8,
        value: u16,
        index: u16,
        data: &[u8],
        timeout: Duration,
    ) -> Result<usize, Error> {
        self.control
            .control_out_blocking(
                Control {
                    control_type: ControlType::Vendor,
                    recipient: Recipient::Device,
                    request,
                    value,
                    index,
                },
                data,
                timeout,
            )
            .map_err(control_error)
    }
}

/// A blocking control transfer that times out is cancelled by the host;
/// report that as a timeout.
fn control_error(e: TransferError) -> Error {
    match e {
        TransferError::Cancelled => Error::Timeout("control transfer"),
        other => Error::Transfer(other),
    }
}

/// Bulk IN endpoint with a ring of in-flight transfers.
pub struct BulkIn {
    queue: Queue<RequestBuffer>,
    transfer_len: usize,
    depth: usize,
    spare: Vec<Vec<u8>>,
}

impl BulkIn {
    /// Create a reader on `endpoint`. `transfer_len` is the size of each
    /// transfer request and should be a multiple of the endpoint's maximum
    /// packet size; `depth` is the number of transfers kept in flight.
    pub fn new(interface: &nusb::Interface, endpoint: u8, transfer_len: usize, depth: usize) -> Self {
        Self {
            queue: interface.bulk_in_queue(endpoint),
            transfer_len,
            depth: depth.max(1),
            spare: Vec::new(),
        }
    }

    /// Size in bytes of each transfer request.
    pub fn transfer_len(&self) -> usize {
        self.transfer_len
    }

    /// Number of transfers currently in flight.
    pub fn pending(&self) -> usize {
        self.queue.pending()
    }

    /// Top the ring up to its configured depth, reusing returned buffers
    /// where available.
    pub fn fill(&mut self) {
        while self.queue.pending() < self.depth {
            let req = match self.spare.pop() {
                Some(buf) => RequestBuffer::reuse(buf, self.transfer_len),
                None => RequestBuffer::new(self.transfer_len),
            };
            self.queue.submit(req);
        }
    }

    /// Hand a buffer obtained from [`next`](Self::next) back for reuse.
    pub fn recycle(&mut self, buf: Vec<u8>) {
        if self.spare.len() < self.depth {
            self.spare.push(buf);
        }
    }

    /// Wait for the oldest in-flight transfer and return its data. The
    /// ring is topped up before waiting.
    pub async fn next(&mut self) -> Result<Vec<u8>, Error> {
        self.fill();
        let completion = self.queue.next_complete().await;
        match completion.status {
            Ok(()) => Ok(completion.data),
            Err(e) => {
                self.recycle(completion.data);
                Err(Error::Transfer(e))
            }
        }
    }

    /// Blocking variant of [`next`](Self::next) with a timeout. On timeout
    /// the in-flight transfers stay queued.
    pub fn next_blocking(&mut self, timeout: Duration) -> Result<Vec<u8>, Error> {
        match block_on_timeout(self.next(), timeout) {
            Some(result) => result,
            None => Err(Error::Timeout("bulk IN transfer")),
        }
    }

    /// Cancel all in-flight transfers and wait for them to be returned.
    pub fn cancel(&mut self) {
        self.queue.cancel_all();
        while self.queue.pending() > 0 {
            match block_on_timeout(self.queue.next_complete(), Duration::from_secs(1)) {
                Some(completion) => self.recycle(completion.data),
                None => break,
            }
        }
    }

    /// Discard any data the device still has queued on this endpoint by
    /// reading until the endpoint stays idle for `idle`. Gives up after
    /// [`FLUSH_LIMIT`] even if data keeps arriving, so a device that never
    /// goes quiet cannot stall the caller.
    pub fn flush(&mut self, idle: Duration) {
        let deadline = Instant::now() + FLUSH_LIMIT;
        while Instant::now() < deadline {
            match self.next_blocking(idle) {
                Ok(buf) => self.recycle(buf),
                Err(_) => break,
            }
        }
        self.cancel();
    }

    /// Clear a halt condition on the endpoint. No transfers may be pending.
    pub fn clear_halt(&mut self) -> Result<(), Error> {
        self.cancel();
        Ok(self.queue.clear_halt()?)
    }
}

impl Drop for BulkIn {
    fn drop(&mut self) {
        self.cancel();
    }
}

/// Bulk OUT endpoint with a bounded number of in-flight transfers and a
/// pool of reusable buffers.
pub struct BulkOut {
    queue: Queue<Vec<u8>>,
    depth: usize,
    spare: Vec<Vec<u8>>,
}

impl BulkOut {
    /// Create a writer on `endpoint` allowing up to `depth` transfers in
    /// flight.
    pub fn new(interface: &nusb::Interface, endpoint: u8, depth: usize) -> Self {
        Self {
            queue: interface.bulk_out_queue(endpoint),
            depth: depth.max(1),
            spare: Vec::new(),
        }
    }

    /// Number of transfers currently in flight.
    pub fn pending(&self) -> usize {
        self.queue.pending()
    }

    /// Take an empty buffer from the pool.
    pub fn buffer(&mut self) -> Vec<u8> {
        let mut buf = self.spare.pop().unwrap_or_default();
        buf.clear();
        buf
    }

    /// Wait for the oldest in-flight transfer to complete and return its
    /// buffer to the pool.
    async fn reap(&mut self) -> Result<(), Error> {
        let completion = self.queue.next_complete().await;
        let status = completion.status;
        if self.spare.len() < self.depth {
            self.spare.push(completion.data.reuse());
        }
        status.map_err(Error::Transfer)
    }

    /// Queue one transfer. Waits for a slot if `depth` transfers are
    /// already in flight.
    pub async fn submit(&mut self, data: Vec<u8>) -> Result<(), Error> {
        while self.queue.pending() >= self.depth {
            self.reap().await?;
        }
        self.queue.submit(data);
        Ok(())
    }

    /// Wait until every queued transfer has completed.
    pub async fn drain(&mut self) -> Result<(), Error> {
        let mut result = Ok(());
        while self.queue.pending() > 0 {
            if let Err(e) = self.reap().await {
                result = Err(e);
            }
        }
        result
    }

    /// Send one transfer and wait for it, with a timeout.
    pub fn send_blocking(&mut self, data: Vec<u8>, timeout: Duration) -> Result<(), Error> {
        let sent = block_on_timeout(
            async {
                self.submit(data).await?;
                self.drain().await
            },
            timeout,
        );
        match sent {
            Some(result) => result,
            None => {
                self.cancel();
                Err(Error::Timeout("bulk OUT transfer"))
            }
        }
    }

    /// Cancel all in-flight transfers and wait for them to be returned.
    pub fn cancel(&mut self) {
        self.queue.cancel_all();
        while self.queue.pending() > 0 {
            if block_on_timeout(self.reap(), Duration::from_secs(1)).is_none() {
                break;
            }
        }
    }
}

impl Drop for BulkOut {
    fn drop(&mut self) {
        self.cancel();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn id_classification() {
        assert!(is_b2xx(0x2500, 0x0020));
        assert!(is_b2xx(0x2500, 0x0021));
        assert!(is_b2xx(0x3923, 0x7814));
        assert!(!is_b2xx(0x04B4, 0x00F3));
        assert!(!is_b2xx(0x2500, 0x0002));
        assert!(is_fx3_bootloader(0x04B4, 0x00F3));
        assert!(is_fx3_bootloader(0x04B4, 0x00F0));
        assert!(!is_fx3_bootloader(0x2500, 0x0020));
    }

    #[test]
    fn block_on_runs_ready_and_woken_futures() {
        assert_eq!(block_on(async { 7 }), 7);
        let (tx, rx) = tokio::sync::oneshot::channel();
        let t = thread::spawn(move || {
            thread::sleep(Duration::from_millis(20));
            tx.send(42u32).unwrap();
        });
        assert_eq!(block_on(rx).unwrap(), 42);
        t.join().unwrap();
    }

    #[test]
    fn block_on_timeout_expires() {
        let (_tx, rx) = tokio::sync::oneshot::channel::<u8>();
        let start = Instant::now();
        assert!(block_on_timeout(rx, Duration::from_millis(30)).is_none());
        assert!(start.elapsed() >= Duration::from_millis(30));
        assert_eq!(block_on_timeout(async { 1 }, Duration::from_millis(30)), Some(1));
    }
}
