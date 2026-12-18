/*
 * spi_bus.c
 *
 *  Created on: Jun 11, 2026
 *      Author: andrey
 */

#include "drivers/spi_bus.h"

#include "app_queues.h"
#include "cmsis_os.h"
#include "main.h"

#include <stddef.h>
#include <stdbool.h>
#include <string.h>

extern SPI_HandleTypeDef hspi1;

#define SPI_BUS_MUTEX_WAIT_TICKS    20U
#define SPI_BUS_CS_SETTLE_TICKS     1U

/*
 * Physical chip-select line and SPI clock phase required by one logical device.
 * All chip-select lines are active-low. CPHA is device-specific: MCP41100
 * digital potentiometers use SPI mode 0, while ADS8688 uses SPI mode 1.
 */
typedef struct {
	GPIO_TypeDef *port;
	uint16_t pin;
	uint32_t clk_phase;
} SpiBusCs_t;

/*
 * SPI1 chip-select and clock-phase map.
 * MCP_0..MCP_7 use CS_1..CS_8 and SPI mode 0.
 * ADS8688 uses CS_9 and SPI mode 1.
 */
static const SpiBusCs_t g_spi_bus_cs[SPI_BUS_DEVICE_COUNT] = {
		[SPI_BUS_DEVICE_MCP_0] = { CS_1_GPIO_Port, CS_1_Pin, SPI_PHASE_1EDGE },
		[SPI_BUS_DEVICE_MCP_1] = { CS_2_GPIO_Port, CS_2_Pin, SPI_PHASE_1EDGE },
		[SPI_BUS_DEVICE_MCP_2] = { CS_3_GPIO_Port, CS_3_Pin, SPI_PHASE_1EDGE },
		[SPI_BUS_DEVICE_MCP_3] = { CS_4_GPIO_Port, CS_4_Pin, SPI_PHASE_1EDGE },
		[SPI_BUS_DEVICE_MCP_4] = { CS_5_GPIO_Port, CS_5_Pin, SPI_PHASE_1EDGE },
		[SPI_BUS_DEVICE_MCP_5] = { CS_6_GPIO_Port, CS_6_Pin, SPI_PHASE_1EDGE },
		[SPI_BUS_DEVICE_MCP_6] = { CS_7_GPIO_Port, CS_7_Pin, SPI_PHASE_1EDGE },
		[SPI_BUS_DEVICE_MCP_7] = { CS_8_GPIO_Port, CS_8_Pin, SPI_PHASE_1EDGE },
		[SPI_BUS_DEVICE_ADC] = { CS_9_GPIO_Port, CS_9_Pin, SPI_PHASE_2EDGE }, };

/*
 * SPI bus diagnostic counters.
 * They are kept in this layer because they describe shared bus discipline,
 * not ADS8688 or MCP protocol behavior. These counters are firmware-local
 * until a future read-only F020/F021 diagnostic block explicitly advertises
 * them; they are not part of F007 GET_STATUS.
 */
static volatile SpiBusDiagnostics_t g_spi_bus_diag;

/*
 * Record the latest SPI bus status and count grouped infrastructure errors.
 */
static void SpiBus_RecordStatus(SpiBusStatus_t status) {
	g_spi_bus_diag.last_status = (uint32_t) status;

	switch (status) {
	case SPI_BUS_INVALID_DEVICE:
		g_spi_bus_diag.invalid_device_count++;
		break;

	case SPI_BUS_INVALID_ARG:
		g_spi_bus_diag.invalid_arg_count++;
		break;

	case SPI_BUS_MUTEX_TIMEOUT:
		g_spi_bus_diag.mutex_timeout_count++;
		break;

	case SPI_BUS_ISR_CONTEXT:
		g_spi_bus_diag.isr_reject_count++;
		break;

	case SPI_BUS_HAL_TIMEOUT:
		g_spi_bus_diag.hal_timeout_count++;
		break;

	case SPI_BUS_HAL_ERROR:
		g_spi_bus_diag.hal_error_count++;
		g_spi_bus_diag.last_hal_error = HAL_SPI_GetError(&hspi1);
		break;

	case SPI_BUS_OK:
		break;

	default:
		break;
	}
}

static bool SpiBus_IsInIsr(void) {
	return (__get_IPSR() != 0U);
}

/*
 * Validate logical SPI device and return its chip-select descriptor.
 * All public transaction functions must use this helper before touching CS.
 */
static SpiBusStatus_t SpiBus_GetCs(SpiBusDevice_t device,
		const SpiBusCs_t **out_cs) {
	if (out_cs == NULL) {
		SpiBus_RecordStatus(SPI_BUS_INVALID_ARG);
		return SPI_BUS_INVALID_ARG;
	}

	*out_cs = NULL;

	if ((uint32_t) device >= (uint32_t) SPI_BUS_DEVICE_COUNT) {
		SpiBus_RecordStatus(SPI_BUS_INVALID_DEVICE);
		return SPI_BUS_INVALID_DEVICE;
	}

	*out_cs = &g_spi_bus_cs[device];

	return SPI_BUS_OK;
}

/*
 * Select one SPI slave.
 * The caller must pass a chip-select descriptor validated by SpiBus_GetCs().
 */
static void SpiBus_Select(const SpiBusCs_t *cs) {
	HAL_GPIO_WritePin(cs->port, cs->pin, GPIO_PIN_RESET);
}

/*
 * Release one SPI slave.
 * The caller must pass a chip-select descriptor validated by SpiBus_GetCs().
 */
static void SpiBus_Deselect(const SpiBusCs_t *cs) {
	HAL_GPIO_WritePin(cs->port, cs->pin, GPIO_PIN_SET);
}

/*
 * Release every SPI slave on the shared SPI1 bus.
 * All chip-select lines are active-low, so idle state is GPIO_PIN_SET.
 *
 * This function does not start an SPI transfer and does not take spi_mutex.
 * It is used to force the bus into a known idle state before/after
 * transactions or during recovery.
 */
void SpiBus_DeassertAllCs(void) {
	for (uint32_t i = 0U; i < (uint32_t) SPI_BUS_DEVICE_COUNT; i++) {
		HAL_GPIO_WritePin(g_spi_bus_cs[i].port, g_spi_bus_cs[i].pin,
				GPIO_PIN_SET);
	}
}

/*
 * Apply the SPI clock phase required by the selected device.
 *
 * The shared SPI1 bus serves two device families with different SPI modes:
 * MCP41100 requires mode 0 (CPHA=1EDGE), ADS8688 requires mode 1
 * (CPHA=2EDGE). CPHA may only change while the SPI peripheral is disabled and
 * all chip-select lines are idle HIGH. The caller must hold spi_mutex.
 *
 * HAL_SPI_Init() is used instead of a direct CR1 write so the HAL handle and
 * the peripheral stay consistent. The active phase is cached and updated only
 * after a successful reconfiguration; a failed reconfiguration forces the next
 * transaction to retry.
 */
static SpiBusStatus_t SpiBus_ApplyClockPhase(uint32_t clk_phase) {
	static uint32_t active_clk_phase = 0xFFFFFFFFU;

	if (active_clk_phase == clk_phase) {
		return SPI_BUS_OK;
	}

	SpiBus_DeassertAllCs();

	hspi1.Init.CLKPhase = clk_phase;

	if (HAL_SPI_Init(&hspi1) != HAL_OK) {
		active_clk_phase = 0xFFFFFFFFU;
		SpiBus_RecordStatus(SPI_BUS_HAL_ERROR);
		return SPI_BUS_HAL_ERROR;
	}

	active_clk_phase = clk_phase;

	return SPI_BUS_OK;
}

/*
 * Execute one blocking SPI transmit transaction.
 * The transaction is protected by spi_mutex and always releases chip-select
 * before returning to the caller.
 */
SpiBusStatus_t SpiBus_Transmit(SpiBusDevice_t device, const uint8_t *tx_data,
		uint16_t len, uint32_t timeout_ms) {
	const SpiBusCs_t *cs = NULL;
	SpiBusStatus_t status;
	HAL_StatusTypeDef hal_status;

	if (SpiBus_IsInIsr()) {
		SpiBus_RecordStatus(SPI_BUS_ISR_CONTEXT);
		return SPI_BUS_ISR_CONTEXT;
	}

	if ((tx_data == NULL) || (len == 0U)) {
		SpiBus_RecordStatus(SPI_BUS_INVALID_ARG);
		return SPI_BUS_INVALID_ARG;
	}

	status = SpiBus_GetCs(device, &cs);
	if (status != SPI_BUS_OK) {
		return status;
	}

	if (osMutexAcquire(spi_mutexHandle, SPI_BUS_MUTEX_WAIT_TICKS) != osOK) {
		SpiBus_RecordStatus(SPI_BUS_MUTEX_TIMEOUT);
		return SPI_BUS_MUTEX_TIMEOUT;
	}

	status = SpiBus_ApplyClockPhase(cs->clk_phase);
	if (status != SPI_BUS_OK) {
		(void) osMutexRelease(spi_mutexHandle);
		return status;
	}

	SpiBus_Select(cs);

	/*
	 * HAL SPI transmit API is not const-correct, but it does not modify
	 * the transmit buffer.
	 */
	hal_status = HAL_SPI_Transmit(&hspi1, (uint8_t*) tx_data, len, timeout_ms);

	SpiBus_Deselect(cs);

	if (hal_status == HAL_OK) {
		g_spi_bus_diag.tx_count++;
		status = SPI_BUS_OK;
	} else if (hal_status == HAL_TIMEOUT) {
		status = SPI_BUS_HAL_TIMEOUT;
	} else {
		status = SPI_BUS_HAL_ERROR;
	}

	SpiBus_RecordStatus(status);

	(void) osMutexRelease(spi_mutexHandle);

	return status;
}

/*
 * Execute one blocking SPI transmit/receive transaction.
 * The transaction is protected by spi_mutex and always releases chip-select
 * before returning to the caller.
 */
SpiBusStatus_t SpiBus_TransmitReceive(SpiBusDevice_t device,
		const uint8_t *tx_data, uint8_t *rx_data, uint16_t len,
		uint32_t timeout_ms) {
	const SpiBusCs_t *cs = NULL;
	SpiBusStatus_t status;
	HAL_StatusTypeDef hal_status;

	if (SpiBus_IsInIsr()) {
		SpiBus_RecordStatus(SPI_BUS_ISR_CONTEXT);
		return SPI_BUS_ISR_CONTEXT;
	}

	if ((tx_data == NULL) || (rx_data == NULL) || (len == 0U)) {
		SpiBus_RecordStatus(SPI_BUS_INVALID_ARG);
		return SPI_BUS_INVALID_ARG;
	}

	status = SpiBus_GetCs(device, &cs);
	if (status != SPI_BUS_OK) {
		return status;
	}

	if (osMutexAcquire(spi_mutexHandle, SPI_BUS_MUTEX_WAIT_TICKS) != osOK) {
		SpiBus_RecordStatus(SPI_BUS_MUTEX_TIMEOUT);
		return SPI_BUS_MUTEX_TIMEOUT;
	}

	status = SpiBus_ApplyClockPhase(cs->clk_phase);
	if (status != SPI_BUS_OK) {
		(void) osMutexRelease(spi_mutexHandle);
		return status;
	}

	SpiBus_Select(cs);

	hal_status = HAL_SPI_TransmitReceive(&hspi1, (uint8_t*) tx_data, rx_data,
			len, timeout_ms);

	SpiBus_Deselect(cs);

	if (hal_status == HAL_OK) {
		g_spi_bus_diag.txrx_count++;
		status = SPI_BUS_OK;
	} else if (hal_status == HAL_TIMEOUT) {
		status = SPI_BUS_HAL_TIMEOUT;
	} else {
		status = SPI_BUS_HAL_ERROR;
	}

	SpiBus_RecordStatus(status);

	(void) osMutexRelease(spi_mutexHandle);

	return status;
}

/*
 * Copy SPI bus diagnostics into caller-provided storage.
 * The snapshot is protected from interrupt updates by a short critical section.
 * This API is not protocol-visible in the current firmware.
 */
void SpiBus_GetDiagnostics(SpiBusDiagnostics_t *out) {
	uint32_t primask;

	if (out == NULL) {
		SpiBus_RecordStatus(SPI_BUS_INVALID_ARG);
		return;
	}

	primask = __get_PRIMASK();
	__disable_irq();

	memcpy(out, (const void*) &g_spi_bus_diag, sizeof(*out));

	if (primask == 0U) {
		__enable_irq();
	}
}
