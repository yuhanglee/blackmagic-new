#include <stddef.h>
#include <stdint.h>

#define STM32H7_OCTOSPI_DR 0x50U

void __attribute__((naked, used, section(".entry"))) stm32h7_flash_write_stub(
	const uint32_t peripheral_base, uint8_t *const src, const size_t length)
{
	(void)peripheral_base;
	(void)src;
	(void)length;
	__asm__("ldr r4, =#0x20020000\n"
			"mov sp, r4\n"
			"bl stm32h7_flash_write\n"
			"bkpt #1\n");
}

static void __attribute__((used, section(".entry"))) stm32h7_flash_write(
	const uint32_t peripheral_base, const void *const buffer, const size_t length)
{
	const uint8_t *const data = (const uint8_t *)buffer;
	for (size_t i = 0; i < length; i += 4) {
		const uint32_t word = *(const uint32_t *)&data[i];
		*((volatile uint32_t *)(peripheral_base + STM32H7_OCTOSPI_DR)) = word;
	}
}
