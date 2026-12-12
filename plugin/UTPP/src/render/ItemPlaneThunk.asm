; Hook thunks of the item render plane module (game 2.51 code layout), x64 MASM.
;
; In the 2.51 code layout the plane setter is inlined into the skinned mesh handler, the morph target handler and the plane
; map. The game stores the new plane with one instruction, `mov [component+138h],plane`. The hooking interface of the loader
; is attached at that instruction (src/render/ItemPlane.cpp): it replaces the instruction by a jump to one of the thunks below
; and returns a trampoline that runs the replaced instruction and jumps back.
;
;   UtppItemPlaneThunkSkinned   component in rdi, plane in esi   (skinned mesh handler)
;   UtppItemPlaneThunkMorph     component in rdi, plane in esi   (morph target handler)
;   UtppItemPlaneThunkMap       component in rsi, plane in r14d  (plane map)
;
; A thunk is entered by a jump, so no return address is on the stack. It leaves every register, the flags and the stack
; pointer as it found them, except the plane register: it calls
;     int32_t UtppItemPlaneDecide(void* component, int32_t plane)
; and puts the result into the plane register (the 32-bit write clears the upper half, as the game's own 32-bit writes do).
; Then it jumps to the trampoline, which stores the decided plane and returns to the next instruction of the game.
; Saved and restored here: RFLAGS, RAX, RCX, RDX, R8-R11 and XMM0-XMM5 (what the callee may change). RBX is the one
; non-volatile register used for the original RSP; the callee keeps the others and XMM6-XMM15. The stack is aligned to 16
; bytes and 32 bytes of shadow space are reserved for the call, whatever RSP was on entry.
;
; The trampoline variables are filled by the loader's hooking interface when the hook is attached.

EXTERN UtppItemPlaneDecide:PROC

PUBLIC UtppItemPlaneThunkSkinned
PUBLIC UtppItemPlaneThunkMorph
PUBLIC UtppItemPlaneThunkMap
PUBLIC g_utppItemPlaneTrampSkinned
PUBLIC g_utppItemPlaneTrampMorph
PUBLIC g_utppItemPlaneTrampMap

.data
ALIGN 8
g_utppItemPlaneTrampSkinned QWORD 0
g_utppItemPlaneTrampMorph   QWORD 0
g_utppItemPlaneTrampMap     QWORD 0

.code

; Frame below the saved registers: 32 bytes shadow space, then XMM0-XMM5 (6 x 16 bytes).
PLANE_THUNK MACRO thunkName, componentReg, planeReg32, trampVar
thunkName PROC
    pushfq
    push    rax
    push    rcx
    push    rdx
    push    r8
    push    r9
    push    r10
    push    r11
    push    rbx
    mov     rbx, rsp
    sub     rsp, 128
    and     rsp, -16
    movups  xmmword ptr [rsp+32], xmm0
    movups  xmmword ptr [rsp+48], xmm1
    movups  xmmword ptr [rsp+64], xmm2
    movups  xmmword ptr [rsp+80], xmm3
    movups  xmmword ptr [rsp+96], xmm4
    movups  xmmword ptr [rsp+112], xmm5
    cld
    mov     rcx, componentReg
    mov     edx, planeReg32
    call    UtppItemPlaneDecide
    mov     planeReg32, eax
    movups  xmm0, xmmword ptr [rsp+32]
    movups  xmm1, xmmword ptr [rsp+48]
    movups  xmm2, xmmword ptr [rsp+64]
    movups  xmm3, xmmword ptr [rsp+80]
    movups  xmm4, xmmword ptr [rsp+96]
    movups  xmm5, xmmword ptr [rsp+112]
    mov     rsp, rbx
    pop     rbx
    pop     r11
    pop     r10
    pop     r9
    pop     r8
    pop     rdx
    pop     rcx
    pop     rax
    popfq
    jmp     qword ptr [trampVar]
thunkName ENDP
ENDM

PLANE_THUNK UtppItemPlaneThunkSkinned, rdi, esi, g_utppItemPlaneTrampSkinned
PLANE_THUNK UtppItemPlaneThunkMorph, rdi, esi, g_utppItemPlaneTrampMorph
PLANE_THUNK UtppItemPlaneThunkMap, rsi, r14d, g_utppItemPlaneTrampMap

END
