; Test driver for the hook thunks of src/render/ItemPlaneThunk.asm (x64 MASM). Used only by tests/ItemPlaneThunkTest.cpp.
;
;   UtppThunkDriverRun(in, thunk)   loads every general register, the flags and XMM0-XMM15 from `in` (ThunkState: gpr[16] in
;                                   hardware order rax rcx rdx rbx rsp rbp rsi rdi r8..r15, flags, xmm[16]), sets RSP to
;                                   gpr[4] and jumps to the thunk, like the game does at the hooked instruction.
;   UtppItemPlaneDecide             the fake decide function the thunk calls: records its arguments, the alignment of RSP and the
;                                   flags at entry, uses its shadow space, clobbers RAX RCX RDX R8-R11 XMM0-XMM5 and the arithmetic
;                                   flags, and returns g_fakeReturn.
;   UtppDriverTramp1..3             the fake trampolines: record every register, RSP, the flags and XMM0-XMM15 in
;                                   g_driverCapture, then return from UtppThunkDriverRun to the caller.

PUBLIC UtppThunkDriverRun
PUBLIC UtppItemPlaneDecide
PUBLIC UtppDriverTramp1
PUBLIC UtppDriverTramp2
PUBLIC UtppDriverTramp3
PUBLIC g_driverCapture
PUBLIC g_driverWhich
PUBLIC g_fakeComponent
PUBLIC g_fakePlane
PUBLIC g_fakeEntryRsp
PUBLIC g_fakeEntryFlags
PUBLIC g_fakeCalls
PUBLIC g_fakeReturn

.data
ALIGN 16
g_driverCapture  BYTE 400 DUP (0)   ; same layout as ThunkState: gpr[16] (0..127), flags (128), xmm[16] (144..399)
g_driverSavedRsp QWORD 0
g_driverThunk    QWORD 0
g_driverWhich    DWORD 0
g_fakePlane      DWORD 0
g_fakeCalls      DWORD 0
g_fakeReturn     DWORD 0
g_fakeComponent  QWORD 0
g_fakeEntryRsp   QWORD 0
g_fakeEntryFlags QWORD 0

.code

UtppThunkDriverRun PROC
    push    rbx
    push    rbp
    push    rdi
    push    rsi
    push    r12
    push    r13
    push    r14
    push    r15
    sub     rsp, 168
    movups  xmmword ptr [rsp+0], xmm6
    movups  xmmword ptr [rsp+16], xmm7
    movups  xmmword ptr [rsp+32], xmm8
    movups  xmmword ptr [rsp+48], xmm9
    movups  xmmword ptr [rsp+64], xmm10
    movups  xmmword ptr [rsp+80], xmm11
    movups  xmmword ptr [rsp+96], xmm12
    movups  xmmword ptr [rsp+112], xmm13
    movups  xmmword ptr [rsp+128], xmm14
    movups  xmmword ptr [rsp+144], xmm15
    mov     qword ptr [g_driverSavedRsp], rsp
    mov     qword ptr [g_driverThunk], rdx
    mov     r15, rcx
    movups  xmm0, xmmword ptr [r15+144]
    movups  xmm1, xmmword ptr [r15+160]
    movups  xmm2, xmmword ptr [r15+176]
    movups  xmm3, xmmword ptr [r15+192]
    movups  xmm4, xmmword ptr [r15+208]
    movups  xmm5, xmmword ptr [r15+224]
    movups  xmm6, xmmword ptr [r15+240]
    movups  xmm7, xmmword ptr [r15+256]
    movups  xmm8, xmmword ptr [r15+272]
    movups  xmm9, xmmword ptr [r15+288]
    movups  xmm10, xmmword ptr [r15+304]
    movups  xmm11, xmmword ptr [r15+320]
    movups  xmm12, xmmword ptr [r15+336]
    movups  xmm13, xmmword ptr [r15+352]
    movups  xmm14, xmmword ptr [r15+368]
    movups  xmm15, xmmword ptr [r15+384]
    mov     rsp, qword ptr [r15+32]
    push    qword ptr [r15+128]
    popfq
    mov     rax, qword ptr [r15+0]
    mov     rcx, qword ptr [r15+8]
    mov     rdx, qword ptr [r15+16]
    mov     rbx, qword ptr [r15+24]
    mov     rbp, qword ptr [r15+40]
    mov     rsi, qword ptr [r15+48]
    mov     rdi, qword ptr [r15+56]
    mov     r8, qword ptr [r15+64]
    mov     r9, qword ptr [r15+72]
    mov     r10, qword ptr [r15+80]
    mov     r11, qword ptr [r15+88]
    mov     r12, qword ptr [r15+96]
    mov     r13, qword ptr [r15+104]
    mov     r14, qword ptr [r15+112]
    mov     r15, qword ptr [r15+120]
    jmp     qword ptr [g_driverThunk]
UtppThunkDriverRun ENDP

; Reached by the jump at the end of a thunk. Nothing is clobbered before the registers are stored.
DriverCapture PROC
    mov     qword ptr [g_driverCapture+0], rax
    mov     qword ptr [g_driverCapture+8], rcx
    mov     qword ptr [g_driverCapture+16], rdx
    mov     qword ptr [g_driverCapture+24], rbx
    mov     qword ptr [g_driverCapture+32], rsp
    mov     qword ptr [g_driverCapture+40], rbp
    mov     qword ptr [g_driverCapture+48], rsi
    mov     qword ptr [g_driverCapture+56], rdi
    mov     qword ptr [g_driverCapture+64], r8
    mov     qword ptr [g_driverCapture+72], r9
    mov     qword ptr [g_driverCapture+80], r10
    mov     qword ptr [g_driverCapture+88], r11
    mov     qword ptr [g_driverCapture+96], r12
    mov     qword ptr [g_driverCapture+104], r13
    mov     qword ptr [g_driverCapture+112], r14
    mov     qword ptr [g_driverCapture+120], r15
    pushfq
    pop     qword ptr [g_driverCapture+128]
    cld                                  ; the test loads DF = 1; the C++ caller needs it clear
    movups  xmmword ptr [g_driverCapture+144], xmm0
    movups  xmmword ptr [g_driverCapture+160], xmm1
    movups  xmmword ptr [g_driverCapture+176], xmm2
    movups  xmmword ptr [g_driverCapture+192], xmm3
    movups  xmmword ptr [g_driverCapture+208], xmm4
    movups  xmmword ptr [g_driverCapture+224], xmm5
    movups  xmmword ptr [g_driverCapture+240], xmm6
    movups  xmmword ptr [g_driverCapture+256], xmm7
    movups  xmmword ptr [g_driverCapture+272], xmm8
    movups  xmmword ptr [g_driverCapture+288], xmm9
    movups  xmmword ptr [g_driverCapture+304], xmm10
    movups  xmmword ptr [g_driverCapture+320], xmm11
    movups  xmmword ptr [g_driverCapture+336], xmm12
    movups  xmmword ptr [g_driverCapture+352], xmm13
    movups  xmmword ptr [g_driverCapture+368], xmm14
    movups  xmmword ptr [g_driverCapture+384], xmm15
    mov     rsp, qword ptr [g_driverSavedRsp]
    movups  xmm6, xmmword ptr [rsp+0]
    movups  xmm7, xmmword ptr [rsp+16]
    movups  xmm8, xmmword ptr [rsp+32]
    movups  xmm9, xmmword ptr [rsp+48]
    movups  xmm10, xmmword ptr [rsp+64]
    movups  xmm11, xmmword ptr [rsp+80]
    movups  xmm12, xmmword ptr [rsp+96]
    movups  xmm13, xmmword ptr [rsp+112]
    movups  xmm14, xmmword ptr [rsp+128]
    movups  xmm15, xmmword ptr [rsp+144]
    add     rsp, 168
    pop     r15
    pop     r14
    pop     r13
    pop     r12
    pop     rsi
    pop     rdi
    pop     rbp
    pop     rbx
    ret
DriverCapture ENDP

UtppDriverTramp1 PROC
    mov     dword ptr [g_driverWhich], 1
    jmp     DriverCapture
UtppDriverTramp1 ENDP

UtppDriverTramp2 PROC
    mov     dword ptr [g_driverWhich], 2
    jmp     DriverCapture
UtppDriverTramp2 ENDP

UtppDriverTramp3 PROC
    mov     dword ptr [g_driverWhich], 3
    jmp     DriverCapture
UtppDriverTramp3 ENDP

UtppItemPlaneDecide PROC
    mov     qword ptr [g_fakeComponent], rcx
    mov     dword ptr [g_fakePlane], edx
    mov     qword ptr [g_fakeEntryRsp], rsp
    inc     dword ptr [g_fakeCalls]
    pushfq
    pop     rax
    mov     qword ptr [g_fakeEntryFlags], rax
    ; the callee may use the 32 bytes of shadow space above its return address
    mov     rax, 0BADBADBADBADBADBh
    mov     qword ptr [rsp+8], rax
    mov     qword ptr [rsp+16], rax
    mov     qword ptr [rsp+24], rax
    mov     qword ptr [rsp+32], rax
    ; every volatile register and XMM0-XMM5
    mov     rcx, rax
    mov     rdx, rax
    mov     r8, rax
    mov     r9, rax
    mov     r10, rax
    mov     r11, rax
    movq    xmm0, rax
    movq    xmm1, rax
    movq    xmm2, rax
    movq    xmm3, rax
    movq    xmm4, rax
    movq    xmm5, rax
    ; the arithmetic flags
    xor     eax, eax
    stc
    mov     eax, dword ptr [g_fakeReturn]
    ret
UtppItemPlaneDecide ENDP

END
