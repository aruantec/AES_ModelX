//! Executable memory for generated code: one read/write/execute region
//! from the OS (VirtualAlloc on Windows, mmap on Linux).

pub struct ExecMem {
    ptr: *mut u8,
    len: usize,
}

#[cfg(windows)]
mod os {
    unsafe extern "system" {
        fn VirtualAlloc(addr: *mut u8, size: usize, kind: u32, protect: u32) -> *mut u8;
        fn VirtualFree(addr: *mut u8, size: usize, kind: u32) -> i32;
    }
    const MEM_COMMIT: u32 = 0x1000;
    const MEM_RESERVE: u32 = 0x2000;
    const MEM_RELEASE: u32 = 0x8000;
    const PAGE_EXECUTE_READWRITE: u32 = 0x40;

    pub fn alloc(len: usize) -> *mut u8 {
        unsafe {
            VirtualAlloc(
                std::ptr::null_mut(),
                len,
                MEM_COMMIT | MEM_RESERVE,
                PAGE_EXECUTE_READWRITE,
            )
        }
    }

    pub fn free(ptr: *mut u8, _len: usize) {
        unsafe {
            VirtualFree(ptr, 0, MEM_RELEASE);
        }
    }
}

#[cfg(any(target_os = "linux", target_os = "android"))]
mod os {
    unsafe extern "C" {
        fn mmap(addr: *mut u8, len: usize, prot: i32, flags: i32, fd: i32, off: i64) -> *mut u8;
        fn munmap(addr: *mut u8, len: usize) -> i32;
    }
    const PROT_RWX: i32 = 7;
    const MAP_PRIVATE_ANONYMOUS: i32 = 0x22;

    pub fn alloc(len: usize) -> *mut u8 {
        let p = unsafe {
            mmap(
                std::ptr::null_mut(),
                len,
                PROT_RWX,
                MAP_PRIVATE_ANONYMOUS,
                -1,
                0,
            )
        };
        if p as isize == -1 {
            std::ptr::null_mut()
        } else {
            p
        }
    }

    pub fn free(ptr: *mut u8, len: usize) {
        unsafe {
            munmap(ptr, len);
        }
    }
}

#[cfg(not(any(windows, target_os = "linux", target_os = "android")))]
mod os {
    pub fn alloc(_len: usize) -> *mut u8 {
        std::ptr::null_mut()
    }

    pub fn free(_ptr: *mut u8, _len: usize) {}
}

impl ExecMem {
    /// None when the OS refuses executable memory (the CPU then
    /// interprets).
    pub fn new(len: usize) -> Option<Self> {
        let ptr = os::alloc(len);
        (!ptr.is_null()).then_some(ExecMem { ptr, len })
    }

    pub fn base(&self) -> u64 {
        self.ptr as u64
    }

    pub fn len(&self) -> usize {
        self.len
    }

    /// Copies `code` to offset `at`.
    pub fn write(&mut self, at: usize, code: &[u8]) {
        assert!(at + code.len() <= self.len);
        unsafe { std::ptr::copy_nonoverlapping(code.as_ptr(), self.ptr.add(at), code.len()) }
    }
}

impl Drop for ExecMem {
    fn drop(&mut self) {
        os::free(self.ptr, self.len);
    }
}
