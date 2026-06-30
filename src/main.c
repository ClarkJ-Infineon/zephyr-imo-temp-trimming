/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * IMO Temperature Trimming for PSOC 4100T Plus — Zephyr Implementation
 *
 * This application demonstrates how to achieve 1% IMO accuracy on the
 * PSOC 4100T Plus by periodically measuring the die temperature via the
 * on-chip SAR ADC temperature sensor and calling the PDL IMO trim function.
 *
 * Based on Infineon KBA: "Achieving 1% IMO accuracy with software
 * calibration on PSOC 4100T Plus"
 *
 * Approach:
 *   - Zephyr kernel timer (k_timer) replaces TCPWM for periodic triggering
 *   - PDL functions called directly for SAR temperature measurement and
 *     IMO trimming (these are PSOC-specific operations with no Zephyr
 *     API equivalent)
 *   - Zephyr logging for status output
 *
 * This implements KBA Scenario 1: ADC is not used elsewhere in the
 * application.
 *
 * Target board: cy8cproto_041tp (CY8CPROTO-041TP)
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/irq.h>
#include <zephyr/devicetree.h>

/* Infineon PDL includes for direct hardware access */
#include "cy_sar.h"
#include "cy_sysclk.h"
#include "cy_gpio.h"

LOG_MODULE_REGISTER(imo_trim, CONFIG_LOG_DEFAULT_LEVEL);

/*
 * --------------------------------------------------------------------------
 *  Configuration Constants
 * --------------------------------------------------------------------------
 */

/* SAR ADC channel used for die temperature measurement */
#define DIETEMP_CHANNEL         (0U)

/* Bandgap reference voltage in millivolts */
#define SAR_BGR_VREF_MV         (1200U)

/* Temperature sensor is internally routed via SARMUX:
 *   Port 7 = internal temperature sensor port
 *   Pin 0  = temperature sensor pin
 */
#define SAR_TEMP_SENSOR_PIN     (0U)
#define SAR_TEMP_SENSOR_PORT    (7U)

/* IMO trim interval in seconds.
 * Adjust based on application requirements and expected temperature
 * rate of change. 10 seconds is a reasonable starting point for most
 * environments.
 */
#define IMO_TRIM_INTERVAL_SEC   (10U)

/* LED for status indication (LED0 on CY8CPROTO-041TP = P5.5 Red LED) */
#define LED0_NODE DT_ALIAS(led0)

/*
 * --------------------------------------------------------------------------
 *  SAR ADC Configuration (matches KBA configuration)
 * --------------------------------------------------------------------------
 */

/* Channel configuration for temperature sensor measurement */
static const cy_stc_sar_channel_config_t temp_channel_config = {
	.addr          = (cy_en_sar_chan_config_port_pin_addr_t)(
				SAR_TEMP_SENSOR_PIN |
				(SAR_TEMP_SENSOR_PORT <<
				 SAR_CHAN_CONFIG_PORT_ADDR_Pos)),
	.differential  = false,
	.resolution    = CY_SAR_MAX_RES,
	.avgEn         = true,
	.sampleTimeSel = CY_SAR_SAMPLE_TIME_0,
	.rangeIntrEn   = false,
	.satIntrEn     = false,
};

/*
 * SAR routing configuration to connect the internal temperature sensor
 * to the ADC input through the SARMUX.
 *
 * CY_SAR_MUX_FW_TEMP_VPLUS:  Connects temp sensor to V+ input
 * CY_SAR_MUX_FW_VSSA_VMINUS: Connects VSSA to V- input (single-ended)
 *
 * CY_SAR_MUX_HW_CTRL_TEMP:   Allows SARSEQ to control temp switch
 * CY_SAR_MUX_HW_CTRL_VSSA:   Allows SARSEQ to control VSSA switch
 */
static const cy_stc_sar_routing_config_t temp_routing_config = {
	.muxSwitch     = CY_SAR_MUX_FW_TEMP_VPLUS |
			 CY_SAR_MUX_FW_VSSA_VMINUS,
	.muxSwitchHwCtrl = CY_SAR_MUX_HW_CTRL_TEMP |
			   CY_SAR_MUX_HW_CTRL_VSSA,
};

/* Full SAR configuration structure */
static const cy_stc_sar_config_t sar_config = {
	.vrefSel          = CY_SAR_VREF_SEL_BGR,
	.vrefBypCapEn     = true,
	.negSel           = CY_SAR_NEG_SEL_VSSA_KELVIN,
	.negVref          = CY_SAR_NEGVREF_HW,
	.boostPump        = false,
	.power            = CY_SAR_NORMAL_PWR,
	.sarMuxDsEn       = false,
	.switchDisable    = false,
	.subResolution    = CY_SAR_SUB_RESOLUTION_8B,
	.leftAlign        = false,
	.singleEndedSigned = true,
	.differentialSigned = true,
	.avgCnt           = CY_SAR_AVG_CNT_256,
	.avgShift         = true,
	.trigMode         = CY_SAR_TRIGGER_MODE_FW_ONLY,
	.eosEn            = false,
	.sampleTime0      = 121,
	.sampleTime1      = 2,
	.sampleTime2      = 2,
	.sampleTime3      = 2,
	.rangeThresLow    = 0UL,
	.rangeThresHigh   = 0UL,
	.rangeCond        = CY_SAR_RANGE_COND_BELOW,
	.chanEn           = 1UL,
	.channelConfig    = {
		&temp_channel_config,
		NULL, NULL, NULL, NULL, NULL, NULL, NULL,
		NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL
	},
	.routingConfig    = &temp_routing_config,
	.vrefMvValue      = SAR_BGR_VREF_MV,
};

/*
 * --------------------------------------------------------------------------
 *  Periodic Trim Timer
 * --------------------------------------------------------------------------
 */

/* Flag set by timer callback to trigger IMO trim in main loop context */
static volatile bool trim_pending;

/* Trim execution counter for logging */
static uint32_t trim_count;

static void imo_trim_timer_handler(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	trim_pending = true;
}

K_TIMER_DEFINE(imo_trim_timer, imo_trim_timer_handler, NULL);

/*
 * --------------------------------------------------------------------------
 *  IMO Trim Procedure
 * --------------------------------------------------------------------------
 *
 * Flow (identical to KBA):
 *   1. Trigger single-shot SAR conversion on temperature channel
 *   2. Wait for conversion to complete
 *   3. Read ADC result (raw counts)
 *   4. Convert counts to temperature (tenths of degrees Celsius)
 *   5. Pass temperature to Cy_SysClk_ImoTempTrim() which interpolates
 *      the factory-calibrated trim values stored in SFLASH
 */
static int perform_imo_trim(void)
{
	int16_t adc_counts;
	int16_t temp_tenth_deg_c;
	cy_en_sar_status_t status;

	/* Step 1: Start a single-shot conversion */
	Cy_SAR_StartConvert(SAR0, CY_SAR_START_CONVERT_SINGLE_SHOT);

	/* Step 2: Wait for conversion to complete */
	status = Cy_SAR_IsEndConversion(SAR0, CY_SAR_WAIT_FOR_RESULT);
	if (status != CY_SAR_SUCCESS) {
		LOG_ERR("SAR conversion failed: %d", status);
		return -EIO;
	}

	/* Step 3: Retrieve the ADC result */
	adc_counts = Cy_SAR_GetResult16(SAR0, DIETEMP_CHANNEL);

	/* Step 4: Convert to temperature in tenths of degrees Celsius */
	temp_tenth_deg_c = Cy_SAR_CountsTo_tenthDegreeC(
		SAR0, DIETEMP_CHANNEL, adc_counts);

	/* Step 5: Trim the IMO based on measured temperature */
	Cy_SysClk_ImoTempTrim(temp_tenth_deg_c);

	trim_count++;

	LOG_INF("IMO trim #%u: ADC=%d, Temp=%d.%d°C",
		trim_count,
		adc_counts,
		temp_tenth_deg_c / 10,
		(temp_tenth_deg_c >= 0) ?
			(temp_tenth_deg_c % 10) :
			((-temp_tenth_deg_c) % 10));

	return 0;
}

/*
 * --------------------------------------------------------------------------
 *  Main
 * --------------------------------------------------------------------------
 */
int main(void)
{
	cy_en_sar_status_t sar_status;

	LOG_INF("=== IMO Temperature Trimming (Zephyr) ===");
	LOG_INF("Board: CY8CPROTO-041TP (PSOC 4100T Plus)");
	LOG_INF("Trim interval: %u seconds", IMO_TRIM_INTERVAL_SEC);

	/* Optional: configure LED for visual trim indication */
#if DT_NODE_EXISTS(LED0_NODE)
	static const struct gpio_dt_spec led =
		GPIO_DT_SPEC_GET(LED0_NODE, gpios);

	if (gpio_is_ready_dt(&led)) {
		gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
	}
#endif

	/*
	 * Initialize the SAR ADC with temperature sensor configuration.
	 *
	 * The Zephyr ADC driver (adc_infineon_sar.c) initializes the SAR
	 * at boot and registers an ISR for the EOS (End-of-Scan) interrupt.
	 * We must:
	 *   1. Disable the SAR to cleanly reconfigure
	 *   2. Disable the SAR NVIC interrupt to prevent the Zephyr ISR
	 *      from consuming our EOS flag during polling
	 *   3. Re-initialize with our temperature sensor config
	 *   4. Explicitly set SARMUX switches for temp sensor routing
	 *
	 * The PSOC 4100T Plus has SFLASH_HAS_DYNAMIC_IMO=1, which enables
	 * factory-calibrated trim data at 7 IMO frequencies x 5 temperature
	 * anchors. Cy_SysClk_ImoTempTrim() linearly interpolates between
	 * these anchors for the measured temperature.
	 */

	/* Disable SAR before reconfiguration */
	Cy_SAR_Disable(SAR0);

	/* Disable SAR EOS interrupt — Zephyr's ADC driver ISR
	 * (ifx_sar_isr) clears the EOS status bit on interrupt, which
	 * races with Cy_SAR_IsEndConversion() polling the same bit.
	 * Two EOS consumers cannot coexist on the same SAR peripheral.
	 * IRQ 22 = pass_interrupt_sar_IRQn on PSOC 4100T Plus (from DTS).
	 */
	irq_disable(DT_IRQ(DT_NODELABEL(adc0), irq));

	sar_status = Cy_SAR_Init(SAR0, &sar_config);
	if (sar_status != CY_SAR_SUCCESS) {
		LOG_ERR("SAR init failed: %d", sar_status);
		return -EIO;
	}

	Cy_SAR_Enable(SAR0);

	/*
	 * Explicitly configure SARMUX analog switches for temp sensor.
	 * While Cy_SAR_Init processes routingConfig, we set these
	 * explicitly to ensure the switches are in the correct state.
	 */
	Cy_SAR_SetAnalogSwitch(SAR0, CY_SAR_MUX_FW_TEMP_VPLUS, true);
	Cy_SAR_SetVssaVminusSwitch(SAR0, true);
	Cy_SAR_SetSwitchSarSeqCtrl(SAR0, CY_SAR_MUX_HW_CTRL_TEMP, true);
	Cy_SAR_SetSwitchSarSeqCtrl(SAR0, CY_SAR_MUX_HW_CTRL_VSSA, true);

	LOG_INF("SAR ADC initialized and enabled");

	/* Perform an initial trim immediately at startup */
	int ret = perform_imo_trim();

	if (ret == 0) {
		LOG_INF("Initial IMO trim complete");
	} else {
		LOG_WRN("Initial IMO trim failed, continuing anyway");
	}

	/*
	 * Start the periodic trim timer.
	 * First expiry after IMO_TRIM_INTERVAL_SEC, then repeating.
	 */
	k_timer_start(&imo_trim_timer,
		       K_SECONDS(IMO_TRIM_INTERVAL_SEC),
		       K_SECONDS(IMO_TRIM_INTERVAL_SEC));

	LOG_INF("Periodic IMO trimming started (every %u sec)", IMO_TRIM_INTERVAL_SEC);
	LOG_INF("---");

	/* Main loop: perform trim when timer fires */
	while (1) {
		if (trim_pending) {
			trim_pending = false;

#if DT_NODE_EXISTS(LED0_NODE)
			if (gpio_is_ready_dt(&led)) {
				gpio_pin_set_dt(&led, 1);
			}
#endif

			perform_imo_trim();

#if DT_NODE_EXISTS(LED0_NODE)
			if (gpio_is_ready_dt(&led)) {
				gpio_pin_set_dt(&led, 0);
			}
#endif
		}

		k_sleep(K_MSEC(100));
	}

	return 0;
}
