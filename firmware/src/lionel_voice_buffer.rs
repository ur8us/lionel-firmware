//! Lend a decoder-owned audio queue to the output task only for a live session.
use core::{
    cell::RefCell,
    mem::{MaybeUninit, align_of, size_of},
    ptr::NonNull,
};
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};

struct Published<T>(NonNull<T>);
// The pointer is dereferenced only with the cross-core critical section held.
unsafe impl<T: Send> Send for Published<T> {}

pub struct VoiceBuffer<T>(Mutex<CriticalSectionRawMutex, RefCell<Option<Published<T>>>>);

impl<T: Send> VoiceBuffer<T> {
    pub const fn new() -> Self {
        Self(Mutex::new(RefCell::new(None)))
    }

    pub fn with(&self, use_queue: impl FnOnce(&mut T)) {
        self.0.lock(|cell| {
            if let Some(queue) = cell.borrow_mut().as_mut() {
                // SAFETY: publish() retains the storage until the pointer is
                // removed under this same lock. No reference leaves the closure.
                use_queue(unsafe { queue.0.as_mut() });
            }
        });
    }

    pub fn publish(
        &self,
        memory: &mut [MaybeUninit<u64>],
        queue: T,
        run: impl FnOnce(&mut [MaybeUninit<u64>]),
    ) {
        const {
            assert!(align_of::<T>() <= align_of::<u64>());
        }
        let (storage, remaining) = memory.split_at_mut(size_of::<T>().div_ceil(8));
        let ptr = NonNull::new(storage.as_mut_ptr().cast::<T>()).unwrap();
        // SAFETY: storage is aligned, exclusively borrowed and long enough for T.
        unsafe {
            ptr.write(queue);
        }
        self.0.lock(|cell| {
            assert!(cell.borrow().is_none());
            *cell.borrow_mut() = Some(Published(ptr));
        });
        struct Unpublish<'a, T>(&'a VoiceBuffer<T>);
        impl<T> Drop for Unpublish<'_, T> {
            fn drop(&mut self) {
                self.0.0.lock(|cell| {
                    let queue = cell.borrow_mut().take().unwrap();
                    // SAFETY: all readers have left and the loan is still live.
                    unsafe {
                        queue.0.drop_in_place();
                    }
                });
            }
        }
        let _loan = Unpublish(self);
        run(remaining);
    }
}
