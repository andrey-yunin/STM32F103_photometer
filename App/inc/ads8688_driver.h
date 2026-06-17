/*
 * ads8688_driver.h
 *
 *  Created on: Jun 16, 2026
 *      Author: andrey
 */

#ifndef INC_ADS8688_DRIVER_H_
#define INC_ADS8688_DRIVER_H_

#include <stdint.h>

#define ADS8688_CHANNEL_COUNT        8U
#define ADS8688_SPI_TIMEOUT_MS       10U

/*
 * Physical ADS8688 input channels.
 *
 * Wavelength meaning is owned by the photometer domain layer.
 * This enum only describes ADC channel numbers.
 */
typedef enum {
	ADS8688_CHANNEL_0 = 0,
	ADS8688_CHANNEL_1,
	ADS8688_CHANNEL_2,
	ADS8688_CHANNEL_3,
	ADS8688_CHANNEL_4,
	ADS8688_CHANNEL_5,
	ADS8688_CHANNEL_6,
	ADS8688_CHANNEL_7,
	ADS8688_CHANNEL_COUNT_ENUM
} Ads8688Channel_t;

/*
 * Driver-level status for ADS8688 operations.
 *
 * The driver maps lower-level SpiBusStatus_t values into ADS8688-specific
 * statuses. Upper layers must not depend on HAL or raw SPI bus internals.
 */
typedef enum {
	ADS8688_OK = 0,
	ADS8688_INVALID_CHANNEL,
	ADS8688_INVALID_ARG,
	ADS8688_SPI_INVALID_DEVICE,
	ADS8688_SPI_INVALID_ARG,
	ADS8688_SPI_MUTEX_TIMEOUT,
	ADS8688_SPI_ISR_CONTEXT,
	ADS8688_SPI_TIMEOUT,
	ADS8688_SPI_HAL_ERROR,
	ADS8688_SEQUENCE_UNVALIDATED,
	ADS8688_PROTOCOL_ERROR,
	ADS8688_INTERNAL_ERROR
} Ads8688Status_t;

/*
 * ADS8688 driver diagnostics.
 *
 * These counters describe driver/API/SPI behavior only. A successful SPI
 * transaction is not yet a metrological validation of the ADC reading.
 */
typedef struct {
	uint32_t read_count;
	uint32_t invalid_channel_count;
	uint32_t invalid_arg_count;
	uint32_t spi_invalid_device_count;
	uint32_t spi_invalid_arg_count;
	uint32_t spi_mutex_timeout_count;
	uint32_t spi_isr_context_count;
	uint32_t spi_timeout_count;
	uint32_t spi_hal_error_count;
	uint32_t sequence_unvalidated_count;
	uint32_t protocol_error_count;
	uint32_t internal_error_count;
	uint32_t last_status;
	uint32_t last_spi_status;
	uint32_t last_channel;
	uint32_t last_command;
	uint32_t last_raw;
} Ads8688Diagnostics_t;

/*
 * Read one ADS8688 channel as raw 16-bit ADC code.
 *
 * The channel-to-wavelength mapping stays in task_photometer or a future
 * photometer domain module.
 */
Ads8688Status_t Ads8688_ReadChannel(Ads8688Channel_t channel, uint16_t *raw);

/*
 * Copy current driver diag ller-provided storage.
 *
 * If out is NULL, the driver records an invalid argument event and returns.
 */
void Ads8688_GetDiagnostics(Ads8688Diagnostics_t *out);


#endif /* INC_ADS8688_DRIVER_H_ */
