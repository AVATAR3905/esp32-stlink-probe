.syntax unified
.cpu cortex-m3
.thumb

.section .isr_vector, "a", %progbits
.align 2
.word _estack
.word Reset_Handler
.word NMI_Handler
.word HardFault_Handler
.word MemManage_Handler
.word BusFault_Handler
.word UsageFault_Handler
.word 0
.word 0
.word 0
.word 0
.word SVC_Handler
.word DebugMon_Handler
.word 0
.word PendSV_Handler
.word SysTick_Handler

.section .text
.thumb_func
.global Reset_Handler
Reset_Handler:
    ldr r0, =_estack
    mov sp, r0
    /* copy .data from flash to sram */
    ldr r1, =_sdata
    ldr r2, =_edata
    ldr r3, =_etext
copy_data:
    cmp r1, r2
    bge 1f
    ldr r0, [r3], #4
    str r0, [r1], #4
    b copy_data
1:
    /* zero .bss */
    ldr r1, =_sbss
    ldr r2, =_ebss
zero_bss:
    cmp r1, r2
    bge 2f
    movs r0, #0
    str r0, [r1], #4
    b zero_bss
2:
    bl main
    b .

.weak NMI_Handler
.thumb_func
NMI_Handler:
    b .
.weak HardFault_Handler
.thumb_func
HardFault_Handler:
    b .
.weak MemManage_Handler
.thumb_func
MemManage_Handler:
    b .
.weak BusFault_Handler
.thumb_func
BusFault_Handler:
    b .
.weak UsageFault_Handler
.thumb_func
UsageFault_Handler:
    b .
.weak SVC_Handler
.thumb_func
SVC_Handler:
    b .
.weak DebugMon_Handler
.thumb_func
DebugMon_Handler:
    b .
.weak PendSV_Handler
.thumb_func
PendSV_Handler:
    b .
.weak SysTick_Handler
.thumb_func
SysTick_Handler:
    b .
