import re

from esphome import automation, pins
import esphome.codegen as cg
from esphome.components import spi, sx126x
import esphome.config_validation as cv
from esphome.const import CONF_BUSY_PIN, CONF_CS_PIN, CONF_ID, CONF_NAME, CONF_SPI_ID, CONF_TRIGGER_ID

DEPENDENCIES = ["spi", "sx126x"]

CONF_SX126X_ID = "sx126x_id"
CONF_DIO1_PIN = "dio1_pin"
CONF_RXEN_PIN = "rxen_pin"
CONF_RX_PERIOD = "rx_period"
CONF_SLEEP_PERIOD = "sleep_period"
CONF_DEVICES = "devices"
CONF_IDENTITY = "identity"
CONF_ON_COMMAND = "on_command"

# SX126x duty-cycle timer step
TICK_US = 15.625

lora_link_ns = cg.esphome_ns.namespace("lora_link")
LoraLink = lora_link_ns.class_("LoraLink", cg.Component, sx126x.SX126xListener)
CommandTrigger = lora_link_ns.class_(
    "CommandTrigger",
    automation.Trigger.template(cg.std_string, cg.uint8, cg.float_, cg.float_, cg.float_),
)


def identity(value):
    value = cv.string_strict(value)
    m = re.fullmatch(r"([0-9a-fA-F]{8}):([0-9a-fA-F]{32})", value)
    if not m:
        raise cv.Invalid("identity must be '<8 hex digit id>:<32 hex digit key>' as printed by provision.py")
    return {"id": int(m[1], 16), "key": bytes.fromhex(m[2])}


def ticks(period, allow_zero=False):
    t = round(period.total_microseconds / TICK_US)
    if not (0 if allow_zero else 1) <= t <= 0xFFFFFF:
        raise cv.Invalid("period out of range")
    return t


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(LoraLink),
        cv.GenerateID(CONF_SX126X_ID): cv.use_id(sx126x.SX126x),
        cv.GenerateID(CONF_SPI_ID): cv.use_id(spi.SPIComponent),
        # Same CS as sx126x, with allow_other_uses on both
        cv.Required(CONF_CS_PIN): pins.gpio_output_pin_schema,
        cv.Required(CONF_BUSY_PIN): pins.gpio_input_pin_schema,
        cv.Required(CONF_DIO1_PIN): pins.internal_gpio_input_pin_schema,
        # Antenna switch receive enable (Wio-SX1262 RF_SW); DIO2 handles TX.
        cv.Optional(CONF_RXEN_PIN): pins.gpio_output_pin_schema,
        cv.Optional(CONF_RX_PERIOD, default="37ms"): cv.positive_time_period_microseconds,
        # 0 = continuous RX
        cv.Optional(CONF_SLEEP_PERIOD, default="480ms"): cv.time_period,
        cv.Required(CONF_DEVICES): cv.ensure_list(
            cv.Schema({cv.Required(CONF_NAME): cv.string_strict, cv.Required(CONF_IDENTITY): identity})
        ),
        cv.Optional(CONF_ON_COMMAND): automation.validate_automation(
            {cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(CommandTrigger)}
        ),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_radio(await cg.get_variable(config[CONF_SX126X_ID])))
    cg.add(var.set_spi_parent(await cg.get_variable(config[CONF_SPI_ID])))
    cg.add(var.set_cs_pin(await cg.gpio_pin_expression(config[CONF_CS_PIN])))
    cg.add(var.set_busy_pin(await cg.gpio_pin_expression(config[CONF_BUSY_PIN])))
    cg.add(var.set_dio1_pin(await cg.gpio_pin_expression(config[CONF_DIO1_PIN])))
    if CONF_RXEN_PIN in config:
        cg.add(var.set_rxen_pin(await cg.gpio_pin_expression(config[CONF_RXEN_PIN])))
    cg.add(var.set_periods(ticks(config[CONF_RX_PERIOD]), ticks(config[CONF_SLEEP_PERIOD], allow_zero=True)))
    for dev in config[CONF_DEVICES]:
        ident = dev[CONF_IDENTITY]
        key = cg.ArrayInitializer(*[cg.RawExpression(f"0x{b:02x}") for b in ident["key"]])
        cg.add(var.add_device(dev[CONF_NAME], ident["id"], key))
    for conf in config.get(CONF_ON_COMMAND, []):
        trigger = cg.new_Pvariable(conf[CONF_TRIGGER_ID], var)
        await automation.build_automation(
            trigger,
            [
                (cg.std_string, "device"),
                (cg.uint8, "command"),
                (cg.float_, "vdd"),
                (cg.float_, "rssi"),
                (cg.float_, "snr"),
            ],
            conf,
        )
