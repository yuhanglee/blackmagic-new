// SPDX-License-Identifier: BSD-3-Clause
/*
 * This file is part of the Black Magic Debug project.
 *
 * Copyright (C) 2026 jiance.zhang
 * Copyright (C) 2026 1BitSquared <info@1bitsquared.com>
 * Written by jiance.zhang <zhangjiance@outlook.com>
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 *    list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * This file implements support for Hpmicro devices, providing
 * memory maps and Flash programming routines.
 *
 * References:
 * https://github.com/hpmicro/hpm_sdk/tree/main/samples/openocd_algo
 * https://github.com/openocd-org/openocd/blob/master/src/flash/nor/hpm_xpi.c
 * https://github.com/hpmicro/hpm_sdk/tree/main/boards/openocd/boards
 */

#include "general.h"
#include "target.h"
#include "target_internal.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "riscv_debug.h"
#include "jep106.h"

#define ANDES_RV_GPR_RA   (1U)  /* x1 - return address */
#define ANDES_RV_GPR_SP   (2U)  /* x2 - stack pointer */
#define ANDES_RV_GPR_A0   (10U) /* x10 - argument/return value 0 */
#define ANDES_RV_GPR_A1   (11U) /* x11 - argument/return value 1 */
#define ANDES_RV_GPR_A2   (12U) /* x12 - argument 2 */
#define ANDES_RV_GPR_A3   (13U) /* x13 - argument 3 */
#define ANDES_RV_GPR_A4   (14U) /* x14 - argument 4 */
#define ANDES_RV_GPR_DPC  (32U) /* Debug Program Counter */

/*
#   - option0:
#       [31:28] Flash probe type
#         0 - SFDP SDR / 1 - SFDP DDR
#         2 - 1-4-4 Read (0xEB, 24-bit address) / 3 - 1-2-2 Read(0xBB, 24-bit address)
#         4 - HyperFLASH 1.8V / 5 - HyperFLASH 3V
#         6 - OctaBus DDR (SPI -> OPI DDR)
#         8 - Xccela DDR (SPI -> OPI DDR)
#         10 - EcoXiP DDR (SPI -> OPI DDR)
#       [27:24] Command Pads after Power-on Reset
#         0 - SPI / 1 - DPI / 2 - QPI / 3 - OPI
#       [23:20] Command Pads after Configuring FLASH
#         0 - SPI / 1 - DPI / 2 - QPI / 3 - OPI
#       [19:16] Quad Enable Sequence (for the device support SFDP 1.0 only)
#         0 - Not needed
#         1 - QE bit is at bit6 in Status Register 1
#         2 - QE bit is at bit1 in Status Register 2
#         3 - QE bit is at bit7 in Status Register 2
#         4 - QE bit is at bit1 in Status Register 2 and should be programmed by 0x31
#       [15:8] Dummy cycles
#         0 - Auto-probed / detected / default value
#         Others - User specified value, for DDR read, the dummy cycles should be 2 * cycles on FLASH datasheet
#       [7:4] Misc.
#         0 - Not used
#         1 - SPI mode
#         2 - Internal loopback
#         3 - External DQS
#       [3:0] Frequency option
#         1 - 30MHz / 2 - 50MHz / 3 - 66MHz / 4 - 80MHz / 5 - 100MHz / 6 - 120MHz / 7 - 133MHz / 8 - 166MHz
#   - option1:
#       [31:20]  Reserved
#       [19:16] IO voltage
#         0 - 3V / 1 - 1.8V
#       [15:12] Pin group
#         0 - 1st group / 1 - 2nd group
#       [11:8] Connection selection
#         0 - CA_CS0 / 1 - CB_CS0 / 2 - CA_CS0 + CB_CS0 (Two FLASH connected to CA and CB respectively)
#       [7:0] Drive Strength
#         0 - Default value 
*/

#define HPM_XPI0_FLASH_BASE (0x80000000U)
#define HPM_XPI1_FLASH_BASE (0x90000000U)
#define HPM_XPI_FLASH_SIZE  (0x0fff0000U)
#define HPM_XPI_PAGE_SIZE   (0x00001000U)

#define HPM_XPI_HDR_DEFAULT  (0xfcf90001U)
#define HPM_XPI_OPT0_DEFAULT (0x00000007U)
#define HPM_XPI_OPT1_DEFAULT (0x00000000U)

/* HPM68XX series memory layout */
#define HPM68XX_XPI_CTL_BASE  (0xf3000000U)
#define HPM68XX_SRAM_ILM_BASE (0x00000000U)
#define HPM68XX_SRAM_ILM_SIZE (256U * 1024U)
#define HPM68XX_SRAM_DLM_BASE (0x00080000U)
#define HPM68XX_SRAM_DLM_SIZE (256U * 1024U)
#define HPM68XX_AXI_SRAM_BASE (0x01200000U)
#define HPM68XX_AXI_SRAM_SIZE (512U * 1024U)
#define HPM68XX_AHB_SRAM_BASE (0xf0400000U)
#define HPM68XX_AHB_SRAM_SIZE (32U * 1024U)
#define HPM68XX_APB_SRAM_BASE (0xF4130000U)
#define HPM68XX_APB_SRAM_SIZE (16U * 1024U)

/* HPM67XX series memory layout */
#define HPM67XX_XPI_CTL_BASE  (0xf3040000U)
#define HPM67XX_SRAM_ILM_BASE (0x00000000U)
#define HPM67XX_SRAM_ILM_SIZE (256U * 1024U)
#define HPM67XX_SRAM_DLM_BASE (0x00080000U)
#define HPM67XX_SRAM_DLM_SIZE (256U * 1024U)
#define HPM67XX_AXI_SRAM_BASE (0x01080000U)
#define HPM67XX_AXI_SRAM_SIZE (1024U * 1024U)
#define HPM67XX_AHB_SRAM_BASE (0xf0300000U)
#define HPM67XX_AHB_SRAM_SIZE (32U * 1024U)
#define HPM67XX_APB_SRAM_BASE (0xf40f0000U)
#define HPM67XX_APB_SRAM_SIZE (8U * 1024U)

/* HPM53XX series memory layout */
#define HPM53XX_XPI_CTL_BASE  (0xf3000000U)
#define HPM53XX_XPI_HDR       (HPM_XPI_HDR_DEFAULT + 1U)
#define HPM53XX_XPI_OPT0      (0x00000005U)
#define HPM53XX_XPI_OPT1      (0x00001000U)
#define HPM53XX_SRAM_ILM_BASE (0x00000000U)
#define HPM53XX_SRAM_ILM_SIZE (256U * 1024U)
#define HPM53XX_SRAM_DLM_BASE (0x00080000U)
#define HPM53XX_SRAM_DLM_SIZE (256U * 1024U)
#define HPM53XX_AHB_SRAM_BASE (0xf0400000U)
#define HPM53XX_AHB_SRAM_SIZE (32U * 1024U)

#define HPM_ALGO_LOAD_BASE_ADDR  (0x00000000)
#define HPM_ALGO_STACK_BASE_ADDR (HPM_ALGO_LOAD_BASE_ADDR + 10240)
#define HPM_ALGO_BUFF_BASE_ADDR  (HPM_ALGO_STACK_BASE_ADDR + 256)

/* 
https://github.com/hpmicro/hpm_sdk/blob/main/samples/openocd_algo/src/func_table.S
*/
/* 
  .section .func_table, "ax"
  .global _init
_init:
  jal flash_init
  ebreak
  jal flash_erase
  ebreak
  jal flash_program
  ebreak
  jal flash_read
  ebreak
  jal flash_get_info
  ebreak
  jal flash_erase_chip
  ebreak
  jal flash_deinit
  ebreak
*/

#define HPM_FLASH_ENTRY_LEN  (4U)
#define HPM_FLASH_INIT       (0U)
#define HPM_FLASH_ERASE      (0x6U)
#define HPM_FLASH_PROGRAM    (0xcU)
#define HPM_FLASH_READ       (0x12U)
#define HPM_FLASH_GET_INFO   (0x18U)
#define HPM_FLASH_ERASE_CHIP (0x1eU)
#define HPM_FLASH_DEINIT     (0x24U)

#define HPM_ALGO_ERASE_TIMEOUT (100000)
#define HPM_ALGO_WRITE_TIMEOUT (10000)
#define HPM_ALGO_CMD_TIMEOUT   (500)

/* RISC-V CSR register values for HPMicro chips */
#define HPM_ARCHID_ANDES_D45 (0x80000045U) /* marchid for Andes D45 core */
#define HPM_ARCHID_ANDES_D25 (0x80000025U) /* marchid for Andes D25 core */
#define HPM_IMPLID_HPM68XX   (0x00000D00U) /* mimpid for HPM68XX */
#define HPM_IMPLID_HPM67XX   (0x00000330U) /* mimpid for HPM67XX */
#define HPM_IMPLID_HPM53XX   (0x00000410U) /* mimpid for HPM53XX */

/* HPMicro chip identification via RISC-V CSR registers (mvendorid, marchid, mimpid)
 * Note: mvendorid is already converted by BlackMagic (0x31E -> 0x61E)
 */
typedef struct {
	uint32_t vendor;  /* mvendorid (converted) */
	uint32_t arch;    /* marchid */
	uint32_t impl;    /* mimpid */
	const char *name; /* Chip name */
} hpm_chip_id_t;

static const hpm_chip_id_t hpm_chip_table[] = {
	{JEP106_MANUFACTURER_ANDES, HPM_ARCHID_ANDES_D45, HPM_IMPLID_HPM68XX, "HPM68xx"},
	{JEP106_MANUFACTURER_ANDES, HPM_ARCHID_ANDES_D45, HPM_IMPLID_HPM67XX, "HPM67xx"},
	{JEP106_MANUFACTURER_ANDES, HPM_ARCHID_ANDES_D25, HPM_IMPLID_HPM53XX, "HPM53xx"}, 
    {0, 0, 0, NULL} /* Terminator */
};

static const char *hpm_identify_chip(uint32_t vendor, uint32_t arch, uint32_t impl)
{
	/* Check if it's HPMicro chip */
	if (vendor != JEP106_MANUFACTURER_ANDES)
		return NULL;

	/* Search for exact match */
	for (size_t i = 0; hpm_chip_table[i].name != NULL; i++) {
		if (hpm_chip_table[i].arch == arch && hpm_chip_table[i].impl == impl) {
			return hpm_chip_table[i].name;
		}
	}

	return NULL; /* Generic fallback */
}

typedef struct {
	uint32_t total_sz_in_bytes;
	uint32_t sector_sz_in_bytes;
} hpm_flash_info_t;

typedef struct {
	uint32_t header;
	uint32_t xpi_base;
	uint32_t flash_base;
	uint32_t flash_size;
	uint32_t sector_size;
	uint32_t opt0;
	uint32_t opt1;
} hpm_xpi_cfg_t;

static hpm_xpi_cfg_t xpi_cfgs;

static const uint8_t hpm_flash_algo[]=
{
    0xef,0x00,0x00,0x05,0x02,0x90,0xef,0x00,0x60,0x0f,0x02,0x90,0xef,0x00,0x60,0x1f,
    0x02,0x90,0xef,0x00,0x00,0x22,0x02,0x90,0xef,0x00,0xc0,0x24,0x02,0x90,0xef,0x00,
    0x60,0x26,0x02,0x90,0xef,0x00,0x80,0x28,0x02,0x90,0x9c,0x41,0x05,0x47,0xbd,0x8b,
    0x63,0x7f,0xf7,0x00,0x9c,0x45,0x05,0x67,0x13,0x07,0x07,0xf0,0xf9,0x8f,0x13,0x07,
    0x00,0x10,0x63,0x96,0xe7,0x00,0x23,0x20,0x05,0x06,0x23,0x22,0x05,0x06,0x82,0x80,
    0x39,0x71,0x22,0xdc,0x17,0x04,0x00,0x00,0x03,0x24,0x44,0x37,0x83,0x47,0x04,0x00,
    0x4a,0xd8,0x06,0xde,0x26,0xda,0x4e,0xd6,0x17,0x09,0x00,0x00,0x03,0x29,0x49,0x36,
    0x23,0x20,0xe9,0x00,0xa5,0xef,0x97,0x04,0x00,0x00,0x83,0xa4,0xa4,0x34,0x3a,0x85,
    0x02,0xcc,0x02,0xce,0xa6,0x87,0x13,0x88,0x04,0x10,0x23,0xa0,0x07,0x00,0x91,0x07,
    0xe3,0x1d,0xf8,0xfe,0x93,0xd7,0x76,0x00,0x89,0x8b,0x17,0x07,0x00,0x00,0x03,0x27,
    0xa7,0x32,0x1c,0xc3,0xb7,0x07,0x02,0x20,0x83,0xa7,0x47,0xf1,0x93,0x09,0xc1,0x00,
    0x2e,0xc6,0xfc,0x47,0x32,0xc8,0x36,0xca,0x4e,0x86,0x97,0x05,0x00,0x00,0x83,0xa5,
    0x65,0x30,0x82,0x97,0x01,0xc9,0xf2,0x50,0x62,0x54,0xd2,0x54,0x42,0x59,0xb2,0x59,
    0x21,0x61,0x82,0x80,0x03,0x25,0x09,0x00,0xce,0x85,0x81,0x3f,0x83,0x47,0x04,0x00,
    0x23,0x8a,0x04,0x02,0x81,0xe7,0x85,0x47,0x23,0x00,0xf4,0x00,0xf2,0x50,0x62,0x54,
    0xd2,0x54,0x42,0x59,0xb2,0x59,0x01,0x45,0x21,0x61,0x82,0x80,0x01,0x11,0x97,0x07,
    0x00,0x00,0x83,0xa7,0x27,0x2c,0x22,0xcc,0x03,0xd4,0x87,0x02,0x26,0xca,0x4a,0xc8,
    0x06,0xce,0x4e,0xc6,0x52,0xc4,0x56,0xc2,0x5a,0xc0,0x2a,0x04,0xb2,0x84,0x2e,0x89,
    0x63,0x7e,0x86,0x00,0x01,0x45,0xc9,0xec,0xf2,0x40,0x62,0x44,0xd2,0x44,0x42,0x49,
    0xb2,0x49,0x22,0x4a,0x92,0x4a,0x02,0x4b,0x05,0x61,0x82,0x80,0xb3,0xf9,0x85,0x02,
    0x33,0x0a,0x34,0x41,0x63,0x0d,0x44,0x03,0x37,0x07,0x02,0x20,0x03,0x27,0x47,0xf1,
    0x17,0x0b,0x00,0x00,0x03,0x2b,0x4b,0x27,0x97,0x0a,0x00,0x00,0x83,0xaa,0x4a,0x27,
    0x03,0x28,0x87,0x01,0x83,0x25,0x0b,0x00,0x03,0xa5,0x0a,0x00,0x52,0x87,0xca,0x86,
    0x3e,0x86,0x02,0x98,0x55,0xf9,0xa6,0x99,0xb3,0x84,0x89,0x40,0x52,0x99,0xe3,0x73,
    0x94,0xfa,0x17,0x0b,0x00,0x00,0x03,0x2b,0x2b,0x24,0x97,0x0a,0x00,0x00,0x83,0xaa,
    0x2a,0x24,0x37,0x0a,0x02,0x20,0x97,0x09,0x00,0x00,0x83,0xa9,0xa9,0x22,0x21,0xa0,
    0x22,0x99,0x63,0x77,0x94,0x02,0x83,0x27,0x4a,0xf1,0x83,0x25,0x0b,0x00,0x03,0xa5,
    0x0a,0x00,0xdc,0x53,0xca,0x86,0x4e,0x86,0x82,0x97,0x81,0x8c,0x75,0xd1,0xad,0xb7,
    0x17,0x0b,0x00,0x00,0x03,0x2b,0x4b,0x20,0x97,0x0a,0x00,0x00,0x83,0xaa,0x4a,0x20,
    0xb7,0x07,0x02,0x20,0x83,0xa7,0x47,0xf1,0x62,0x44,0x83,0x25,0x0b,0x00,0x03,0xa5,
    0x0a,0x00,0xf2,0x40,0xb2,0x49,0x22,0x4a,0x92,0x4a,0x02,0x4b,0x9c,0x4f,0x26,0x87,
    0xca,0x86,0xd2,0x44,0x42,0x49,0x17,0x06,0x00,0x00,0x03,0x26,0xa6,0x1c,0x05,0x61,
    0x82,0x87,0xb7,0x07,0x02,0x20,0x83,0xa7,0x47,0xf1,0x2e,0x87,0x03,0xa8,0x87,0x02,
    0x97,0x07,0x00,0x00,0x83,0xa7,0x47,0x1b,0x8c,0x43,0x97,0x07,0x00,0x00,0x83,0xa7,
    0x27,0x1b,0x88,0x43,0xb6,0x87,0xb2,0x86,0x17,0x06,0x00,0x00,0x03,0x26,0x86,0x19,
    0x02,0x88,0xb7,0x07,0x02,0x20,0x83,0xa7,0x47,0xf1,0xae,0x88,0x32,0x87,0x03,0xa8,
    0xc7,0x02,0x97,0x07,0x00,0x00,0x83,0xa7,0x27,0x18,0x8c,0x43,0x97,0x07,0x00,0x00,
    0x83,0xa7,0x07,0x18,0x88,0x43,0x17,0x06,0x00,0x00,0x03,0x26,0xa6,0x16,0xb6,0x87,
    0xc6,0x86,0x02,0x88,0x91,0xcd,0x97,0x07,0x00,0x00,0x83,0xa7,0xa7,0x15,0x98,0x53,
    0x83,0xd7,0x67,0x02,0x01,0x45,0x2a,0x07,0xaa,0x07,0x98,0xc1,0xdc,0xc1,0x82,0x80,
    0x09,0x45,0x82,0x80,0xb7,0x07,0x02,0x20,0x83,0xa7,0x47,0xf1,0x17,0x07,0x00,0x00,
    0x03,0x27,0x87,0x13,0x0c,0x43,0x17,0x07,0x00,0x00,0x03,0x27,0x67,0x13,0xdc,0x4f,
    0x08,0x43,0x17,0x06,0x00,0x00,0x03,0x26,0xe6,0x11,0x82,0x87,0x82,0x80,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0xbc,0x02,0x00,0x00,0xb4,0x02,0x00,0x00,0xb8,0x02,0x00,0x00,0xb0,0x02,0x00,0x00,
    0xff,0xff,0xff,0xff,0x00,0x00,0x00,0x00,
};

static bool hpm_xpi_cmd_load(target_s *const target, int argc, const char **argv)
{
	(void)argc;
	(void)argv;
	/* load flash algo */
	target_mem32_write(target, HPM_ALGO_LOAD_BASE_ADDR, hpm_flash_algo, sizeof(hpm_flash_algo));
	return true;
}

static bool hpm_xpi_cmd_init(target_s *const target, int argc, const char **argv)
{
	(void)argc;
	(void)argv;
	uint32_t tmp = 0;
	uint32_t timeout = 0;
	tmp = HPM_ALGO_STACK_BASE_ADDR;
	/* uint32_t flash_init(uint32_t flash_base, uint32_t header, uint32_t opt0, uint32_t opt1, uint32_t xpi_base_addr) */
	target_reg_write(target, ANDES_RV_GPR_SP, &tmp, sizeof(tmp));                                 /* set sp  */
	target_reg_write(target, ANDES_RV_GPR_A0, &xpi_cfgs.flash_base, sizeof(xpi_cfgs.flash_base)); /* set flash addr  */
	target_reg_write(target, ANDES_RV_GPR_A1, &xpi_cfgs.header, sizeof(xpi_cfgs.header));         /* set flash header  */
	target_reg_write(target, ANDES_RV_GPR_A2, &xpi_cfgs.opt0, sizeof(xpi_cfgs.opt0));             /* set flash op0  */
	target_reg_write(target, ANDES_RV_GPR_A3, &xpi_cfgs.opt1, sizeof(xpi_cfgs.opt1));             /* set flash op1  */
	target_reg_write(target, ANDES_RV_GPR_A4, &xpi_cfgs.xpi_base, sizeof(xpi_cfgs.xpi_base));     /* set flash io_base  */
	tmp = HPM_ALGO_LOAD_BASE_ADDR + HPM_FLASH_INIT;
	target_reg_write(target, ANDES_RV_GPR_DPC, &tmp, sizeof(tmp)); /* set pc  */
	tmp = HPM_ALGO_LOAD_BASE_ADDR + HPM_FLASH_INIT + HPM_FLASH_ENTRY_LEN;
	target_reg_write(target, ANDES_RV_GPR_RA, &tmp, sizeof(tmp)); /* set ra  */
	target_halt_resume(target, false);                          /* run flash algo */
	do {
		if (target_halt_poll(target, NULL) == TARGET_HALT_BREAKPOINT)
			break;
		platform_delay(10);
	} while (timeout++ < HPM_ALGO_CMD_TIMEOUT);
	target_reg_read(target, ANDES_RV_GPR_A0, &tmp, sizeof(tmp));
	if (tmp != 0 || timeout >= HPM_ALGO_WRITE_TIMEOUT)
		return false;
	return true;
}

static bool hpm_xpi_cmd_info(target_s *const target, int argc, const char **argv)
{
	(void)argc;
	(void)argv;
	uint32_t tmp = 0;
	uint32_t timeout = 0;
	/* uint32_t flash_get_info(uint32_t flash_base, hpm_flash_info_t *flash_info) */
	hpm_flash_info_t flash_info;
	tc_printf(target, "  cfg_xpi_header: 0x%" PRIx32 " \n", xpi_cfgs.header);
	tc_printf(target, "  cfg_flash_base: 0x%" PRIx32 " \n", xpi_cfgs.flash_base);
	tc_printf(target, "  cfg_flash_size: 0x%" PRIx32 " \n", xpi_cfgs.flash_size);
	tc_printf(target, "    cfg_xpi_base: 0x%" PRIx32 " \n", xpi_cfgs.xpi_base);
	tc_printf(target, "        cfg_opt0: 0x%" PRIx32 " \n", xpi_cfgs.opt0);
	tc_printf(target, "        cfg_opt1: 0x%" PRIx32 " \n", xpi_cfgs.opt1);
	hpm_xpi_cmd_load(target, 0, NULL);
	hpm_xpi_cmd_init(target, 0, NULL);
	tmp = HPM_ALGO_STACK_BASE_ADDR;
	target_reg_write(target, ANDES_RV_GPR_SP, &tmp, sizeof(tmp));                                 /* set sp  */
	target_reg_write(target, ANDES_RV_GPR_A0, &xpi_cfgs.flash_base, sizeof(xpi_cfgs.flash_base)); /* set flash addr  */
	tmp = HPM_ALGO_BUFF_BASE_ADDR;
	target_reg_write(target, ANDES_RV_GPR_A1, &tmp, sizeof(tmp)); /* set flash header  */
	tmp = HPM_ALGO_LOAD_BASE_ADDR + HPM_FLASH_GET_INFO;
	target_reg_write(target, ANDES_RV_GPR_DPC, &tmp, sizeof(tmp)); /* set pc  */
	tmp = HPM_ALGO_LOAD_BASE_ADDR + HPM_FLASH_GET_INFO + HPM_FLASH_ENTRY_LEN;
	target_reg_write(target, ANDES_RV_GPR_RA, &tmp, sizeof(tmp)); /* set ra  */
	target_halt_resume(target, false);                          /* run flash algo */
	do {
		if (target_halt_poll(target, NULL) == TARGET_HALT_BREAKPOINT)
			break;
		platform_delay(10);
	} while (timeout++ < HPM_ALGO_CMD_TIMEOUT);
	target_reg_read(target, ANDES_RV_GPR_A0, &tmp, sizeof(tmp));
	if (tmp != 0 || timeout >= HPM_ALGO_WRITE_TIMEOUT)
		return true;
	target->mem_read(target, &flash_info, HPM_ALGO_BUFF_BASE_ADDR, sizeof(flash_info)); /* get flash info */
	tc_printf(target, " real total size: 0x%" PRIx32 "  \n", flash_info.total_sz_in_bytes);
	tc_printf(target, "real sector size: 0x%" PRIx32 " \n", flash_info.sector_sz_in_bytes);
	return true;
}

static bool hpm_xpi_cmd_erase(target_s *const target, int argc, const char **argv)
{
	(void)argc;
	(void)argv;
	uint32_t tmp = 0;
	uint32_t timeout = 0;
	/* uint32_t flash_erase(uint32_t flash_base, uint32_t address, uint32_t size) */
	tmp = HPM_ALGO_STACK_BASE_ADDR;
	target_reg_write(target, ANDES_RV_GPR_SP, &tmp, sizeof(tmp));                                 /* set sp  */
	target_reg_write(target, ANDES_RV_GPR_A0, &xpi_cfgs.flash_base, sizeof(xpi_cfgs.flash_base)); /* set flash addr  */
	tmp = 0;
	target_reg_write(target, ANDES_RV_GPR_A1, &tmp, sizeof(tmp)); /* set addr  */
	tmp = target->flash->length;
	target_reg_write(target, ANDES_RV_GPR_A2, &tmp, sizeof(tmp)); /* set size  */
	tmp = HPM_ALGO_LOAD_BASE_ADDR + HPM_FLASH_ERASE;
	target_reg_write(target, ANDES_RV_GPR_DPC, &tmp, sizeof(tmp)); /* set pc  */
	tmp = HPM_ALGO_LOAD_BASE_ADDR + HPM_FLASH_ERASE + HPM_FLASH_ENTRY_LEN;
	target_reg_write(target, ANDES_RV_GPR_RA, &tmp, sizeof(tmp)); /* set ra  */
	target_halt_resume(target, false);                          /* run flash algo */
	do {
		if (target_halt_poll(target, NULL) == TARGET_HALT_BREAKPOINT)
			break;
		platform_delay(10);
	} while (timeout++ < HPM_ALGO_ERASE_TIMEOUT);
	target_reg_read(target, ANDES_RV_GPR_A0, &tmp, sizeof(tmp));
	if (tmp != 0 || timeout >= HPM_ALGO_WRITE_TIMEOUT)
		return false;
	return true;
}

/* External Flash Configuration
 *   https://github.com/openocd-org/openocd/blob/master/src/flash/nor/hpm_xpi.c
 *   https://github.com/hpmicro/hpm_sdk/tree/main/boards/openocd/boards
 */
static bool hpm_xpi_cmd_config(target_s *const target, int argc, const char **argv)
{
	if (argc < 4 || argc > 6) {
		DEBUG_ERROR("xpi_cfg args invalid \n");
		return false;
	}
	xpi_cfgs.flash_base = strtoul(argv[1], NULL, 0);
	xpi_cfgs.flash_size = strtoul(argv[2], NULL, 0);
	xpi_cfgs.xpi_base = strtoul(argv[3], NULL, 0);
	switch (argc) {
	case 4:
		xpi_cfgs.header = HPM_XPI_HDR_DEFAULT;
		xpi_cfgs.opt0 = HPM_XPI_OPT0_DEFAULT;
		xpi_cfgs.opt1 = HPM_XPI_OPT1_DEFAULT;
		break;
	case 5:
		xpi_cfgs.header = HPM_XPI_HDR_DEFAULT + 1;
		xpi_cfgs.opt0 = strtoul(argv[4], NULL, 0);
		xpi_cfgs.opt1 = HPM_XPI_OPT1_DEFAULT;
		break;
	case 6:
		xpi_cfgs.header = HPM_XPI_HDR_DEFAULT + 1;
		xpi_cfgs.opt0 = strtoul(argv[4], NULL, 0);
		xpi_cfgs.opt1 = strtoul(argv[5], NULL, 0);
		break;
	default:
		return false;
	}
	target->flash->start = xpi_cfgs.flash_base;
	target->flash->length = xpi_cfgs.flash_size;
	return true;
}

const command_s hpm_xpi_cmd_list[] = {
	{"xpi_cfg", hpm_xpi_cmd_config, "<flash_base> <flash_size> <xpi_base> [opt0] [opt1]"},
	{"xpi_info", hpm_xpi_cmd_info, "hpm_xpi_cmd_info"},
	{NULL, NULL, NULL},
};

static bool hpm_xpi_flash_mass_erase(target_flash_s *const flash, platform_timeout_s *print_progess)
{
    (void)flash;
	(void)print_progess;
	target_s *const target = flash->t;
	hpm_xpi_cmd_load(target, 0, NULL);
	hpm_xpi_cmd_init(target, 0, NULL);
	hpm_xpi_cmd_info(target, 0, NULL);
	hpm_xpi_cmd_erase(target, 0, NULL);
	return true;
}

static bool hpm_xpi_flash_prepare(target_flash_s *const flash)
{
    (void)flash;
	target_s *const target = flash->t;
	uint32_t tmp = 0;
	uint32_t timeout = 0;

	target_mem32_write(target, HPM_ALGO_LOAD_BASE_ADDR, hpm_flash_algo, sizeof(hpm_flash_algo));
	/* write args to flash init register */
	target_reg_write(target, ANDES_RV_GPR_A0, &xpi_cfgs.flash_base, sizeof(xpi_cfgs.flash_base)); /*sizeof(tmp) a0 */
	target_reg_write(target, ANDES_RV_GPR_A1, &xpi_cfgs.header, sizeof(xpi_cfgs.header));         /* a2  */
	target_reg_write(target, ANDES_RV_GPR_A3, &xpi_cfgs.opt1, sizeof(xpi_cfgs.opt1));             /* a3  */
	target_reg_write(target, ANDES_RV_GPR_A4, &xpi_cfgs.xpi_base, sizeof(xpi_cfgs.xpi_base));     /* a4  */
	tmp = HPM_ALGO_LOAD_BASE_ADDR + HPM_FLASH_INIT;                                             /* modify pc */
	target_reg_write(target, ANDES_RV_GPR_DPC, &tmp, sizeof(tmp));
	tmp = HPM_ALGO_LOAD_BASE_ADDR + HPM_FLASH_INIT + HPM_FLASH_ENTRY_LEN; /* modify ra */
	target_reg_write(target, ANDES_RV_GPR_RA, &tmp, sizeof(tmp));
	tmp = HPM_ALGO_STACK_BASE_ADDR;
	target_reg_write(target, ANDES_RV_GPR_SP, &tmp, sizeof(tmp)); /* set sp */
	target_halt_resume(target, false);                          /* run algorithm */
	do {
		if (target_halt_poll(target, NULL) == TARGET_HALT_BREAKPOINT)
			break;
		platform_delay(10);
	} while (timeout++ < HPM_ALGO_CMD_TIMEOUT);
	target_reg_read(target, ANDES_RV_GPR_A0, &tmp, sizeof(tmp));
	if (tmp != 0 || timeout >= HPM_ALGO_WRITE_TIMEOUT)
		return false;
	return true;
}

static bool hpm_xpi_flash_erase(target_flash_s *const flash, target_addr_t addr, size_t len)
{
    (void)flash;
	uint32_t tmp = 0;
	uint32_t timeout = 0;
	target_s *const target = flash->t;
	target_reg_write(target, ANDES_RV_GPR_A0, &xpi_cfgs.flash_base, sizeof(xpi_cfgs.flash_base)); /* set flash base  */
	tmp = addr - xpi_cfgs.flash_base;
	target_reg_write(target, ANDES_RV_GPR_A1, &tmp, sizeof(tmp)); /* set addr offset  */
	target_reg_write(target, ANDES_RV_GPR_A2, &len, sizeof(len)); /* set size  */
	tmp = HPM_ALGO_STACK_BASE_ADDR;
	target_reg_write(target, ANDES_RV_GPR_SP, &tmp, sizeof(tmp)); /* set sp  */
	tmp = HPM_ALGO_LOAD_BASE_ADDR + HPM_FLASH_ERASE;
	target_reg_write(target, ANDES_RV_GPR_DPC, &tmp, sizeof(tmp)); /* set pc  */
	tmp = HPM_ALGO_LOAD_BASE_ADDR + HPM_FLASH_GET_INFO + HPM_FLASH_ENTRY_LEN;
	target_reg_write(target, ANDES_RV_GPR_RA, &tmp, sizeof(tmp)); /* set ra  */
	target_halt_resume(target, false);                          /* run flash algo */
	do {
		if (target_halt_poll(target, NULL) == TARGET_HALT_BREAKPOINT)
			break;
		platform_delay(10);
	} while (timeout++ < HPM_ALGO_ERASE_TIMEOUT);
	target_reg_read(target, ANDES_RV_GPR_A0, &tmp, sizeof(tmp)); /* get return value */
	if (tmp != 0 || timeout >= HPM_ALGO_WRITE_TIMEOUT)
		return false;
	return true;
}

static bool hpm_xpi_flash_write(target_flash_s *const flash, target_addr_t dest, const void *src, size_t len)
{
    (void)flash;
	uint32_t tmp = 0;
	uint32_t timeout = 0;
	target_s *const target = flash->t;
	/* uint32_t flash_program(uint32_t flash_base, uint32_t address, uint32_t *buf, uint32_t size) */
	target_mem32_write(target, HPM_ALGO_BUFF_BASE_ADDR, src, len);                              /* load data to sram */
	target_reg_write(target, ANDES_RV_GPR_A0, &xpi_cfgs.flash_base, sizeof(xpi_cfgs.flash_base)); /* set flash base  */
	tmp = dest - xpi_cfgs.flash_base;
	target_reg_write(target, ANDES_RV_GPR_A1, &tmp, sizeof(tmp)); /* set addr offset  */
	tmp = HPM_ALGO_BUFF_BASE_ADDR;
	target_reg_write(target, ANDES_RV_GPR_A2, &tmp, sizeof(tmp)); /* set size  */
	target_reg_write(target, ANDES_RV_GPR_A3, &len, sizeof(len)); /* set size  */
	tmp = HPM_ALGO_STACK_BASE_ADDR;
	target_reg_write(target, ANDES_RV_GPR_SP, &tmp, sizeof(tmp)); /* set sp  */
	tmp = HPM_ALGO_LOAD_BASE_ADDR + HPM_FLASH_PROGRAM;
	target_reg_write(target, ANDES_RV_GPR_DPC, &tmp, sizeof(tmp)); /* set pc  */
	tmp = HPM_ALGO_LOAD_BASE_ADDR + HPM_FLASH_PROGRAM + HPM_FLASH_ENTRY_LEN;
	target_reg_write(target, ANDES_RV_GPR_RA, &tmp, sizeof(tmp)); /* set ra  */
	target_halt_resume(target, false);                          /* run flash algo */
	do {
		if (target_halt_poll(target, NULL) == TARGET_HALT_BREAKPOINT)
			break;
		platform_delay(10);
	} while (timeout++ < HPM_ALGO_WRITE_TIMEOUT);
	target_reg_read(target, ANDES_RV_GPR_A0, &tmp, sizeof(tmp)); /* get return value */
	if (tmp != 0 || timeout >= HPM_ALGO_WRITE_TIMEOUT)
		return false;
	return true;
}

static void hpm_xpi_add_flash(target_s *const target, uint32_t addr, size_t length, size_t erasesize)
{
	target_flash_s *flash = calloc(1, sizeof(*flash));
	flash->start = addr;
	flash->length = length;
	flash->blocksize = erasesize;
	flash->writesize = erasesize;
	flash->mass_erase = hpm_xpi_flash_mass_erase;
	flash->prepare = hpm_xpi_flash_prepare;
	flash->erase = hpm_xpi_flash_erase;
	flash->write = hpm_xpi_flash_write;
	flash->erased = 0xff;
	target_add_flash(target, flash);
}

bool hpm_xpi_probe(target_s *const target)
{
	/* Get RISC-V hart structure to access CSR values */
	riscv_hart_s *hart = riscv_hart_struct(target);
	if (!hart) {
		DEBUG_WARN("HPM XPI: Failed to get RISC-V hart structure\n");
		return false;
	}

	/* Identify chip using RISC-V CSR registers */
	const char *chip_name = hpm_identify_chip(hart->vendorid, hart->archid, hart->implid);
	if (!chip_name) {
		DEBUG_WARN("HPM XPI: Not an HPMicro chip (vendor=0x%" PRIx32 ")\n", hart->vendorid);
		return false;
	}

	target->driver = chip_name;

	/* Configure memory layout based on architecture and implementation ID */
	if (hart->archid == HPM_ARCHID_ANDES_D45) {
		if (hart->implid == HPM_IMPLID_HPM68XX) {
			/* HPM68XX series */
			xpi_cfgs.xpi_base = HPM68XX_XPI_CTL_BASE;
			xpi_cfgs.flash_base = HPM_XPI0_FLASH_BASE;
			xpi_cfgs.flash_size = HPM_XPI_FLASH_SIZE;
			xpi_cfgs.header = HPM_XPI_HDR_DEFAULT;
			xpi_cfgs.opt0 = HPM_XPI_OPT0_DEFAULT;
			xpi_cfgs.opt1 = HPM_XPI_OPT1_DEFAULT;
			xpi_cfgs.sector_size = HPM_XPI_PAGE_SIZE;
			target_add_ram32(target, HPM68XX_SRAM_ILM_BASE, HPM68XX_SRAM_ILM_SIZE);
			target_add_ram32(target, HPM68XX_SRAM_DLM_BASE, HPM68XX_SRAM_DLM_SIZE);
			target_add_ram32(target, HPM68XX_AXI_SRAM_BASE, HPM68XX_AXI_SRAM_SIZE);
			target_add_ram32(target, HPM68XX_AHB_SRAM_BASE, HPM68XX_AHB_SRAM_SIZE);
			target_add_ram32(target, HPM68XX_APB_SRAM_BASE, HPM68XX_APB_SRAM_SIZE);
		} else if (hart->implid == HPM_IMPLID_HPM67XX) {
			/* HPM67XX series */
			xpi_cfgs.xpi_base = HPM67XX_XPI_CTL_BASE;
			xpi_cfgs.flash_base = HPM_XPI0_FLASH_BASE;
			xpi_cfgs.flash_size = HPM_XPI_FLASH_SIZE;
			xpi_cfgs.header = HPM_XPI_HDR_DEFAULT;
			xpi_cfgs.opt0 = HPM_XPI_OPT0_DEFAULT;
			xpi_cfgs.opt1 = HPM_XPI_OPT1_DEFAULT;
			xpi_cfgs.sector_size = HPM_XPI_PAGE_SIZE;
			target_add_ram32(target, HPM67XX_SRAM_ILM_BASE, HPM67XX_SRAM_ILM_SIZE);
			target_add_ram32(target, HPM67XX_SRAM_DLM_BASE, HPM67XX_SRAM_DLM_SIZE);
			target_add_ram32(target, HPM67XX_AXI_SRAM_BASE, HPM67XX_AXI_SRAM_SIZE);
			target_add_ram32(target, HPM67XX_AHB_SRAM_BASE, HPM67XX_AHB_SRAM_SIZE);
			target_add_ram32(target, HPM67XX_APB_SRAM_BASE, HPM67XX_APB_SRAM_SIZE);
		} else {
			return false;
		}
	} else if (hart->archid == HPM_ARCHID_ANDES_D25) {
		if (hart->implid == HPM_IMPLID_HPM53XX) {
			/* HPM53XX series (Andes D25 core) */
			xpi_cfgs.xpi_base = HPM53XX_XPI_CTL_BASE;
			xpi_cfgs.flash_base = HPM_XPI0_FLASH_BASE;
			xpi_cfgs.flash_size = HPM_XPI_FLASH_SIZE;
			xpi_cfgs.header = HPM53XX_XPI_HDR;
			xpi_cfgs.opt0 = HPM53XX_XPI_OPT0;
			xpi_cfgs.opt1 = HPM53XX_XPI_OPT1;
			xpi_cfgs.sector_size = HPM_XPI_PAGE_SIZE;
			target_add_ram32(target, HPM53XX_SRAM_ILM_BASE, HPM53XX_SRAM_ILM_SIZE);
			target_add_ram32(target, HPM53XX_SRAM_DLM_BASE, HPM53XX_SRAM_DLM_SIZE);
			target_add_ram32(target, HPM53XX_AHB_SRAM_BASE, HPM53XX_AHB_SRAM_SIZE);
		} else {
			return false;
		}
	} else {
		return false;
	}

	hpm_xpi_add_flash(target, xpi_cfgs.flash_base, xpi_cfgs.flash_size, xpi_cfgs.sector_size);
	target_add_commands(target, hpm_xpi_cmd_list, target->driver);
	return true;
}
