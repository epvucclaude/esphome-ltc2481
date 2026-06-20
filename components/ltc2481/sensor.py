import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import i2c, sensor
from esphome.const import (
    CONF_GAIN,
    CONF_TEMPERATURE,
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_VOLTAGE,
    STATE_CLASS_MEASUREMENT,
    UNIT_CELSIUS,
    UNIT_VOLT,
)

CODEOWNERS = ["@local"]
DEPENDENCIES = ["i2c"]
AUTO_LOAD = ["sensor"]

ltc2481_ns = cg.esphome_ns.namespace("ltc2481")
LTC2481 = ltc2481_ns.class_("LTC2481", cg.Component, i2c.I2CDevice, sensor.Sensor)

CONF_VREF = "vref"
CONF_SOURCE = "source"
CONF_SAMPLES = "samples"
CONF_TEMPERATURE_SLOPE = "temperature_slope"

CONFIG_SCHEMA = (
    sensor.sensor_schema(
        LTC2481,
        unit_of_measurement=UNIT_VOLT,
        accuracy_decimals=7,  # overridden at runtime per gain
        device_class=DEVICE_CLASS_VOLTAGE,
        state_class=STATE_CLASS_MEASUREMENT,
    )
    .extend(
        {
            # External reference voltage on REF+ - REF- (volts).
            cv.Optional(CONF_VREF, default=2.5): cv.positive_float,
            # Initial gain; also runtime-settable from YAML via set_gain().
            cv.Optional(CONF_GAIN, default=1): cv.one_of(
                1, 4, 8, 16, 32, 64, 128, 256, int=True
            ),
            # 1 = single reading, 4 = four continuous reads averaged.
            cv.Optional(CONF_SAMPLES, default=1): cv.one_of(1, 4, int=True),
            # "external" differential input, or internal "temperature" sensor.
            cv.Optional(CONF_SOURCE, default="external"): cv.one_of(
                "external", "temperature", lower=True
            ),
            # PTAT slope in V/degC (nominal 1.40mV/degC); calibrate per chip.
            cv.Optional(CONF_TEMPERATURE_SLOPE, default=0.00140): cv.positive_float,
            # Optional second sensor that receives readings when source=temperature.
            cv.Optional(CONF_TEMPERATURE): sensor.sensor_schema(
                unit_of_measurement=UNIT_CELSIUS,
                accuracy_decimals=2,
                device_class=DEVICE_CLASS_TEMPERATURE,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(i2c.i2c_device_schema(0x14))
)


async def to_code(config):
    var = await sensor.new_sensor(config)
    await cg.register_component(var, config)
    await i2c.register_i2c_device(var, config)

    cg.add(var.set_vref(config[CONF_VREF]))
    cg.add(var.set_gain(config[CONF_GAIN]))
    cg.add(var.set_samples(config[CONF_SAMPLES]))
    cg.add(var.set_use_temperature(config[CONF_SOURCE] == "temperature"))
    cg.add(var.set_temperature_slope(config[CONF_TEMPERATURE_SLOPE]))

    if CONF_TEMPERATURE in config:
        tsens = await sensor.new_sensor(config[CONF_TEMPERATURE])
        cg.add(var.set_temperature_sensor(tsens))
