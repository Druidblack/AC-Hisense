import esphome.codegen as cg
from esphome import automation
import esphome.config_validation as cv
from esphome import pins
from esphome.components import climate, uart, sensor, binary_sensor, switch, select, text_sensor, remote_base
from esphome.const import CONF_ID, CONF_UART_ID, CONF_NAME, CONF_TEMPERATURE, ENTITY_CATEGORY_CONFIG, ENTITY_CATEGORY_DIAGNOSTIC, ICON_LIGHTBULB, CONF_FLOW_CONTROL_PIN

CONF_DE_PIN = "de_pin"
CONF_RE_PIN = "re_pin"

AUTO_LOAD = ["climate", "uart", "sensor", "binary_sensor", "switch", "select", "text_sensor", "remote_base"]

ac_hi_ns = cg.esphome_ns.namespace("ac_hi")
ACHIClimate = ac_hi_ns.class_("ACHIClimate", climate.Climate, cg.PollingComponent, uart.UARTDevice)
ACHILEDTargetSwitch = ac_hi_ns.class_("ACHILEDTargetSwitch", switch.Switch)
ACHICommandSoundSwitch = ac_hi_ns.class_("ACHICommandSoundSwitch", switch.Switch)
ACHIMemorySwitch = ac_hi_ns.class_("ACHIMemorySwitch", switch.Switch)
ACHISleepProgramSelect = ac_hi_ns.class_("ACHISleepProgramSelect", select.Select)
ACHIVerticalVaneSelect = ac_hi_ns.class_("ACHIVerticalVaneSelect", select.Select)
ACHIHorizontalVaneSelect = ac_hi_ns.class_("ACHIHorizontalVaneSelect", select.Select)
ACHIHiNanoSwitch = ac_hi_ns.class_("ACHIHiNanoSwitch", switch.Switch)
ACHIIFeelAction = ac_hi_ns.class_("ACHIIFeelAction", automation.Action)

# ESPHome 2025.5+ uses climate.climate_schema(...), older versions still use CLIMATE_SCHEMA.
if hasattr(climate, "climate_schema"):
    BASE_CLIMATE_SCHEMA = climate.climate_schema(ACHIClimate)
    BASE_CLIMATE_EXTRA = {}
else:
    BASE_CLIMATE_SCHEMA = climate.CLIMATE_SCHEMA
    BASE_CLIMATE_EXTRA = {
        cv.GenerateID(): cv.declare_id(ACHIClimate),
    }

CONF_ENABLE_PRESETS = "enable_presets"
CONF_SUPPORTS_VERTICAL_SWING = "supports_vertical_swing"
CONF_SUPPORTS_HORIZONTAL_SWING = "supports_horizontal_swing"
CONF_ADAPTIVE_STARTUP = "adaptive_startup"
CONF_ACK_STATE_SYNC = "ack_state_sync"
CONF_ENABLE_HUMIDITY = "enable_humidity"
CONF_PIPE_TEMPERATURE = "pipe_temperature"
CONF_LED_SWITCH = "led_switch"
CONF_SOUND_SWITCH = "sound_switch"
CONF_MEMORY_SWITCH = "memory_switch"
CONF_SLEEP_PROGRAM = "sleep_program"
CONF_VERTICAL_VANE_POSITION = "vertical_vane_position"
CONF_HORIZONTAL_VANE_POSITION = "horizontal_vane_position"
CONF_HI_NANO_SWITCH = "hi_nano_switch"
CONF_IR_TRANSMITTER_ID = "ir_transmitter_id"
CONF_IFEEL_MQTT_TOPIC = "ifeel_mqtt_topic"
CONF_IFEEL_MQTT_PAYLOAD = "ifeel_mqtt_payload"
CONF_IFEEL_MQTT_QOS = "ifeel_mqtt_qos"
CONF_IFEEL_MQTT_RETAIN = "ifeel_mqtt_retain"
CONF_ENABLED = "enabled"

# Existing optional sensor keys
CONF_SET_TEMPERATURE = "set_temperature"
CONF_ROOM_TEMPERATURE = "room_temperature"
CONF_WIND = "wind"
CONF_SLEEP_STAGE = "sleep_stage"
CONF_MODE_CODE = "mode_code"
CONF_QUIET = "quiet"
CONF_TURBO = "turbo"
CONF_ECONOMY = "economy"
CONF_SWING_UD = "swing_up_down"
CONF_SWING_LR = "swing_left_right"
CONF_POWER_STATUS = "power_status"
CONF_DEVICE_CAPABILITIES = "device_capabilities"
CONF_DEVICE_TYPE = "device_type"
CONF_SOFTWARE_VERSION = "software_version"
CONF_PROTOCOL_VERSION = "protocol_version"
CONF_AC_FAULT = "ac_fault"
CONF_AC_ACTIVE_FAULTS = "ac_active_faults"
CONF_POWER_ON_TIMER_REMAINING = "power_on_timer_remaining"
CONF_POWER_OFF_TIMER_REMAINING = "power_off_timer_remaining"
CONF_POWER_ON_TIMER_ACTIVE = "power_on_timer_active"
CONF_POWER_OFF_TIMER_ACTIVE = "power_off_timer_active"
CONF_POWER_ON_TIMER_TEXT = "power_on_timer"
CONF_POWER_OFF_TIMER_TEXT = "power_off_timer"
CONF_COMP_FR_ACTUAL = "compressor_frequency_actual"
CONF_COMP_FR_SET = "compressor_frequency_set"
CONF_COMP_FR_COMMAND = "compressor_frequency_command"
# Backward-compatible alias for byte 43 used by older YAML configurations.
CONF_COMP_FR = "compressor_frequency"
CONF_OUTDOOR_TEMP = "outdoor_temperature"
CONF_POWER = "power"
CONF_VOLTAGE = "voltage"
CONF_CURRENT = "current"
CONF_OUTDOOR_COND_TEMP = "outdoor_condenser_temperature"
CONF_COMPRESSOR_DISCHARGE_TEMP = "compressor_discharge_temperature"
# Legacy YAML spelling; both this alias and the new key read discharge temperature (byte 45).
CONF_COMPRESSOR_EXHAUST_TEMP = "compressor_exhaust_temperature"

# Indoor humidity fields from the long 0x66 status frame
CONF_INDOOR_HUMIDITY_SETTING = "indoor_humidity_setting"
CONF_INDOOR_HUMIDITY = "indoor_humidity"

# New memory diagnostics sensor keys
CONF_HEAP_FREE = "heap_free"
CONF_HEAP_TOTAL = "heap_total"
CONF_HEAP_USED = "heap_used"
CONF_HEAP_MIN_FREE = "heap_min_free"
CONF_HEAP_MAX_ALLOC = "heap_max_alloc"
CONF_HEAP_FRAGMENTATION = "heap_fragmentation"
CONF_PSRAM_TOTAL = "psram_total"
CONF_PSRAM_FREE = "psram_free"

# Use one default discharge entity, but respect explicitly configured legacy YAML
# without creating a second, duplicate temperature sensor.
DISCHARGE_SENSOR_SCHEMA = sensor.sensor_schema(
    unit_of_measurement="°C", accuracy_decimals=0, icon="mdi:thermometer",
)


def _ensure_discharge_sensor(config):
    if CONF_COMPRESSOR_DISCHARGE_TEMP in config and CONF_COMPRESSOR_EXHAUST_TEMP in config:
        raise cv.Invalid("Choose compressor_discharge_temperature or legacy compressor_exhaust_temperature, not both")
    if CONF_COMPRESSOR_DISCHARGE_TEMP not in config and CONF_COMPRESSOR_EXHAUST_TEMP not in config:
        config[CONF_COMPRESSOR_DISCHARGE_TEMP] = DISCHARGE_SENSOR_SCHEMA(
            {CONF_NAME: "Compressor Discharge Temperature"}
        )
    return config


CONFIG_SCHEMA = cv.All(BASE_CLIMATE_SCHEMA.extend({
    **BASE_CLIMATE_EXTRA,
    cv.Optional(CONF_ENABLE_PRESETS, default=True): cv.boolean,
    # Available motorized louvers. Defaults preserve the legacy four options.
    cv.Optional(CONF_SUPPORTS_VERTICAL_SWING, default=True): cv.boolean,
    cv.Optional(CONF_SUPPORTS_HORIZONTAL_SWING, default=True): cv.boolean,
    cv.Optional(CONF_ADAPTIVE_STARTUP, default=True): cv.boolean,
    cv.Optional(CONF_ACK_STATE_SYNC, default=True): cv.boolean,
    cv.Optional(CONF_ENABLE_HUMIDITY, default=True): cv.boolean,
    # RS-485 direction control for transceivers without auto-direction
    cv.Optional(CONF_FLOW_CONTROL_PIN): pins.gpio_output_pin_schema,
    cv.Optional(CONF_DE_PIN): pins.gpio_output_pin_schema,
    cv.Optional(CONF_RE_PIN): pins.gpio_output_pin_schema,
    cv.Optional(CONF_IR_TRANSMITTER_ID): cv.use_id(remote_base.RemoteTransmitterBase),
    cv.Optional(CONF_IFEEL_MQTT_TOPIC): cv.string_strict,
    cv.Optional(CONF_IFEEL_MQTT_PAYLOAD, default="hex"): cv.one_of("hex", "json", lower=True),
    cv.Optional(CONF_IFEEL_MQTT_QOS, default=0): cv.one_of(0, 1, 2, int=True),
    cv.Optional(CONF_IFEEL_MQTT_RETAIN, default=False): cv.boolean,

    # Core status entities are created by default. Keeping the YAML keys
    # optional preserves backwards compatibility: an explicitly supplied block
    # overrides the built-in name/icon/category instead of creating a duplicate.
    cv.Optional(CONF_SET_TEMPERATURE, default={CONF_NAME: "Temperature Set"}): sensor.sensor_schema(
        unit_of_measurement="°C",
        accuracy_decimals=0,
        icon="mdi:thermometer-check",
    ),
    cv.Optional(CONF_ROOM_TEMPERATURE, default={CONF_NAME: "Temperature Current"}): sensor.sensor_schema(
        unit_of_measurement="°C",
        accuracy_decimals=0,
        icon="mdi:home-thermometer",
    ),
    cv.Optional(CONF_WIND, default={CONF_NAME: "Wind Mode Code"}): sensor.sensor_schema(
        accuracy_decimals=0,
        icon="mdi:fan",
    ),
    cv.Optional(CONF_SLEEP_STAGE, default={CONF_NAME: "Sleep Mode Code"}): sensor.sensor_schema(
        accuracy_decimals=0,
        icon="mdi:sleep",
    ),
    cv.Optional(CONF_MODE_CODE, default={CONF_NAME: "AC Mode Code"}): sensor.sensor_schema(
        accuracy_decimals=0,
        icon="mdi:air-conditioner",
    ),
    cv.Optional(CONF_QUIET, default={CONF_NAME: "Quiet Mode Code"}): sensor.sensor_schema(
        accuracy_decimals=0,
        icon="mdi:fan-off",
    ),
    cv.Optional(CONF_TURBO, default={CONF_NAME: "Turbo Mode Code"}): sensor.sensor_schema(
        accuracy_decimals=0,
        icon="mdi:flash",
    ),
    cv.Optional(CONF_ECONOMY, default={CONF_NAME: "Economy Mode Code"}): sensor.sensor_schema(
        accuracy_decimals=0,
        icon="mdi:leaf",
    ),
    cv.Optional(CONF_SWING_UD, default={CONF_NAME: "Swing Up-Down"}): sensor.sensor_schema(
        accuracy_decimals=0,
        icon="mdi:unfold-more-horizontal",
    ),
    cv.Optional(CONF_SWING_LR, default={CONF_NAME: "Swing Left-Right"}): sensor.sensor_schema(
        accuracy_decimals=0,
        icon="mdi:unfold-more-vertical",
    ),
    cv.Optional(CONF_COMP_FR_ACTUAL, default={CONF_NAME: "Compressor Frequency Actual"}): sensor.sensor_schema(
        unit_of_measurement="Hz",
        accuracy_decimals=0,
        icon="mdi:sine-wave",
    ),
    cv.Optional(CONF_COMP_FR_SET, default={CONF_NAME: "Compressor Frequency Set"}): sensor.sensor_schema(
        unit_of_measurement="Hz",
        accuracy_decimals=0,
        icon="mdi:sine-wave",
    ),
    cv.Optional(CONF_COMP_FR_COMMAND, default={CONF_NAME: "Compressor Frequency Command"}): sensor.sensor_schema(
        unit_of_measurement="Hz",
        accuracy_decimals=0,
        icon="mdi:sine-wave",
    ),
    # Legacy byte-43 frequency entity is also created because existing dashboards
    # may still use it alongside the three explicitly mapped frequency sensors.
    cv.Optional(CONF_COMP_FR, default={CONF_NAME: "Compressor Frequency"}): sensor.sensor_schema(
        unit_of_measurement="Hz",
        accuracy_decimals=0,
        icon="mdi:sine-wave",
    ),
    # Electrical data (long status frame only; see README "Status response")
    cv.Optional(CONF_POWER, default={CONF_NAME: "Power"}): sensor.sensor_schema(
        unit_of_measurement="W", device_class="power", state_class="measurement", accuracy_decimals=0,
    ),
    cv.Optional(CONF_VOLTAGE, default={CONF_NAME: "Voltage"}): sensor.sensor_schema(
        unit_of_measurement="V", device_class="voltage", state_class="measurement", accuracy_decimals=0,
    ),
    cv.Optional(CONF_CURRENT, default={CONF_NAME: "Current"}): sensor.sensor_schema(
        unit_of_measurement="A", device_class="current", state_class="measurement", accuracy_decimals=0,
    ),
    cv.Optional(CONF_OUTDOOR_TEMP, default={CONF_NAME: "Temperature Outdoor"}): sensor.sensor_schema(
        unit_of_measurement="°C",
        accuracy_decimals=0,
        icon="mdi:thermometer",
    ),
    cv.Optional(CONF_OUTDOOR_COND_TEMP, default={CONF_NAME: "Temperature Outdoor Condenser"}): sensor.sensor_schema(
        unit_of_measurement="°C",
        accuracy_decimals=0,
        icon="mdi:thermometer",
    ),
    cv.Optional(CONF_COMPRESSOR_DISCHARGE_TEMP): DISCHARGE_SENSOR_SCHEMA,
    # Legacy alias for an existing configuration; maps to byte 45 after correction.
    cv.Optional(CONF_COMPRESSOR_EXHAUST_TEMP): DISCHARGE_SENSOR_SCHEMA,

    # Created by default. Set enable_humidity: false to omit both entities;
    # ProductType still controls their availability on supported devices.
    cv.Optional(CONF_INDOOR_HUMIDITY_SETTING, default={CONF_NAME: "Indoor Humidity Setting"}): sensor.sensor_schema(unit_of_measurement="%", device_class="humidity", accuracy_decimals=0),
    cv.Optional(CONF_INDOOR_HUMIDITY, default={CONF_NAME: "Indoor Humidity"}): sensor.sensor_schema(unit_of_measurement="%", device_class="humidity", accuracy_decimals=0),

    # Relative onboard timers. The status announcement is transient, so the
    # component latches the last event and counts it down locally.
    cv.Optional(CONF_POWER_ON_TIMER_REMAINING, default={CONF_NAME: "Power-on Timer Remaining"}): sensor.sensor_schema(
        unit_of_measurement="min",
        accuracy_decimals=0,
        icon="mdi:timer-play-outline",
    ),
    cv.Optional(CONF_POWER_OFF_TIMER_REMAINING, default={CONF_NAME: "Power-off Timer Remaining"}): sensor.sensor_schema(
        unit_of_measurement="min",
        accuracy_decimals=0,
        icon="mdi:timer-stop-outline",
    ),
    cv.Optional(CONF_POWER_ON_TIMER_ACTIVE, default={CONF_NAME: "Power-on Timer Active"}): binary_sensor.binary_sensor_schema(
        icon="mdi:timer-play-outline",
    ),
    cv.Optional(CONF_POWER_OFF_TIMER_ACTIVE, default={CONF_NAME: "Power-off Timer Active"}): binary_sensor.binary_sensor_schema(
        icon="mdi:timer-stop-outline",
    ),
    cv.Optional(CONF_POWER_ON_TIMER_TEXT, default={CONF_NAME: "Power-on Timer"}): text_sensor.text_sensor_schema(
        icon="mdi:timer-play-outline",
    ),
    cv.Optional(CONF_POWER_OFF_TIMER_TEXT, default={CONF_NAME: "Power-off Timer"}): text_sensor.text_sensor_schema(
        icon="mdi:timer-stop-outline",
    ),

    # Compact fault exposure from the ordinary long 0x66/0x00 status reply.
    cv.Optional(CONF_AC_FAULT, default={CONF_NAME: "AC Fault"}): binary_sensor.binary_sensor_schema(
        device_class="problem",
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ),
    cv.Optional(CONF_AC_ACTIVE_FAULTS, default={CONF_NAME: "AC Active Faults"}): text_sensor.text_sensor_schema(
        icon="mdi:alert-circle-outline",
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ),

    # Power status is created by default as a text sensor ("ON"/"OFF").
    cv.Optional(CONF_POWER_STATUS, default={CONF_NAME: "Power Status"}): text_sensor.text_sensor_schema(
        icon="mdi:power",
    ),
    # Compact summary of the per-unit ProductType capability reply.
    cv.Optional(CONF_DEVICE_CAPABILITIES, default={CONF_NAME: "Device Capabilities"}): text_sensor.text_sensor_schema(
        icon="mdi:feature-search-outline",
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ),
    # Identifies the indoor controller via the factory DevType command (0x0A/0x04).
    cv.Optional(CONF_DEVICE_TYPE, default={CONF_NAME: "AC Device Type"}): text_sensor.text_sensor_schema(
        icon="mdi:identifier",
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ),
    # Firmware and protocol version are read from factory VerCMD (0x07/0x01).
    cv.Optional(CONF_SOFTWARE_VERSION, default={CONF_NAME: "AC Software Version"}): text_sensor.text_sensor_schema(
        icon="mdi:chip",
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ),
    cv.Optional(CONF_PROTOCOL_VERSION, default={CONF_NAME: "AC Protocol Version"}): text_sensor.text_sensor_schema(
        icon="mdi:serial-port",
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ),

    # Pipe temperature and LED control are also built in by default.
    cv.Optional(CONF_PIPE_TEMPERATURE, default={CONF_NAME: "Temperature Pipe"}): sensor.sensor_schema(
        unit_of_measurement="°C",
        accuracy_decimals=0,
        icon="mdi:coolant-temperature",
    ),
    cv.Optional(CONF_LED_SWITCH, default={CONF_NAME: "AC LED"}): switch.switch_schema(
        ACHILEDTargetSwitch,
        icon=ICON_LIGHTBULB,
        entity_category=ENTITY_CATEGORY_CONFIG,
    ),
    # Command sound switch is created by default. The user may still override its
    # name/icon by specifying sound_switch: in YAML.
    cv.Optional(CONF_SOUND_SWITCH, default={CONF_NAME: "AC Command Sound"}): switch.switch_schema(
        ACHICommandSoundSwitch,
        icon="mdi:volume-high",
        entity_category=ENTITY_CATEGORY_CONFIG,
    ),
    # Memory switch is created by default. OFF keeps the original behavior;
    # ON restores the last active HVAC mode on generic climate.turn_on.
    cv.Optional(CONF_MEMORY_SWITCH, default={CONF_NAME: "Memory"}): switch.switch_schema(
        ACHIMemorySwitch,
        icon="mdi:memory",
        entity_category=ENTITY_CATEGORY_CONFIG,
    ),
    # Selects the program used by the standard Climate Sleep preset.
    cv.Optional(CONF_SLEEP_PROGRAM, default={CONF_NAME: "Sleep Program"}): select.select_schema(
        ACHISleepProgramSelect,
        icon="mdi:sleep",
    ),

    # Opt-in controls for 0x66/0x40 swing8=1 and purify=1 units. Using opt-in
    # schema avoids creating nonfunctional HA entities on legacy AC models.
    cv.Optional(CONF_VERTICAL_VANE_POSITION): select.select_schema(
        ACHIVerticalVaneSelect,
        icon="mdi:arrow-expand-vertical",
    ),
    cv.Optional(CONF_HORIZONTAL_VANE_POSITION): select.select_schema(
        ACHIHorizontalVaneSelect,
        icon="mdi:arrow-expand-horizontal",
    ),
    cv.Optional(CONF_HI_NANO_SWITCH): switch.switch_schema(
        ACHIHiNanoSwitch,
        icon="mdi:air-purifier",
    ),

    # New memory diagnostics sensors (all optional)
    cv.Optional(CONF_HEAP_FREE): sensor.sensor_schema(),
    cv.Optional(CONF_HEAP_TOTAL): sensor.sensor_schema(),
    cv.Optional(CONF_HEAP_USED): sensor.sensor_schema(),
    cv.Optional(CONF_HEAP_MIN_FREE): sensor.sensor_schema(),
    cv.Optional(CONF_HEAP_MAX_ALLOC): sensor.sensor_schema(),
    cv.Optional(CONF_HEAP_FRAGMENTATION): sensor.sensor_schema(),
    cv.Optional(CONF_PSRAM_TOTAL): sensor.sensor_schema(),
    cv.Optional(CONF_PSRAM_FREE): sensor.sensor_schema(),

}).extend(uart.UART_DEVICE_SCHEMA).extend(cv.polling_component_schema("5s")), _ensure_discharge_sensor)

async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await climate.register_climate(var, config)

    uart_comp = await cg.get_variable(config[CONF_UART_ID])
    cg.add(var.set_uart_parent(uart_comp))

    cg.add(var.set_enable_presets(config[CONF_ENABLE_PRESETS]))
    cg.add(var.set_supports_vertical_swing(config[CONF_SUPPORTS_VERTICAL_SWING]))
    cg.add(var.set_supports_horizontal_swing(config[CONF_SUPPORTS_HORIZONTAL_SWING]))
    cg.add(var.set_adaptive_startup(config[CONF_ADAPTIVE_STARTUP]))
    cg.add(var.set_ack_state_sync(config[CONF_ACK_STATE_SYNC]))

    for key, setter in ((CONF_FLOW_CONTROL_PIN, "set_flow_control_pin"),
                        (CONF_DE_PIN, "set_de_pin"), (CONF_RE_PIN, "set_re_pin")):
        if key in config:
            pin = await cg.gpio_pin_expression(config[key])
            cg.add(getattr(var, setter)(pin))

    if tx_id := config.get(CONF_IR_TRANSMITTER_ID):
        tx = await cg.get_variable(tx_id)
        cg.add(var.set_ir_transmitter(tx))

    if topic := config.get(CONF_IFEEL_MQTT_TOPIC):
        cg.add(var.set_ifeel_mqtt_topic(topic))
    cg.add(var.set_ifeel_mqtt_payload_format(config[CONF_IFEEL_MQTT_PAYLOAD]))
    cg.add(var.set_ifeel_mqtt_qos(config[CONF_IFEEL_MQTT_QOS]))
    cg.add(var.set_ifeel_mqtt_retain(config[CONF_IFEEL_MQTT_RETAIN]))

    if (conf := config.get(CONF_VERTICAL_VANE_POSITION)) and config[CONF_SUPPORTS_VERTICAL_SWING]:
        entity = await select.new_select(
            conf,
            options=["Bottom", "Mid-Bottom", "Middle", "Mid-Top", "Top", "Vertical Swing"],
        )
        cg.add(var.set_vertical_vane_select(entity))

    if (conf := config.get(CONF_HORIZONTAL_VANE_POSITION)) and config[CONF_SUPPORTS_HORIZONTAL_SWING]:
        entity = await select.new_select(
            conf,
            options=["Center", "Right", "Left & Right", "Horizontal Swing", "Left"],
        )
        cg.add(var.set_horizontal_vane_select(entity))

    if conf := config.get(CONF_HI_NANO_SWITCH):
        entity = await switch.new_switch(conf)
        cg.add(var.set_hi_nano_switch(entity))

    # Core numeric sensors (built in by default, YAML-overridable)
    if conf := config.get(CONF_SET_TEMPERATURE):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_set_temperature_sensor(sens))

    if conf := config.get(CONF_ROOM_TEMPERATURE):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_room_temperature_sensor(sens))

    if conf := config.get(CONF_WIND):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_wind_sensor(sens))

    if conf := config.get(CONF_SLEEP_STAGE):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_sleep_stage_sensor(sens))

    if conf := config.get(CONF_MODE_CODE):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_mode_code_sensor(sens))

    if conf := config.get(CONF_QUIET):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_quiet_sensor(sens))

    if conf := config.get(CONF_TURBO):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_turbo_sensor(sens))

    if conf := config.get(CONF_ECONOMY):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_economy_sensor(sens))

    if conf := config.get(CONF_SWING_UD):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_swing_ud_sensor(sens))

    if conf := config.get(CONF_SWING_LR):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_swing_lr_sensor(sens))

    if conf := config.get(CONF_COMP_FR_ACTUAL):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_compr_freq_actual_sensor(sens))

    if conf := config.get(CONF_COMP_FR_SET):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_compr_freq_set_sensor(sens))

    if conf := config.get(CONF_COMP_FR_COMMAND):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_compr_freq_command_sensor(sens))

    # Legacy key retained for compatibility. It still publishes status byte 43.
    if conf := config.get(CONF_COMP_FR):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_compr_freq_sensor(sens))

    for key, setter in ((CONF_POWER, "set_power_sensor"), (CONF_VOLTAGE, "set_voltage_sensor"),
                        (CONF_CURRENT, "set_current_sensor")):
        if conf := config.get(key):
            sens = await sensor.new_sensor(conf)
            cg.add(getattr(var, setter)(sens))

    if conf := config.get(CONF_OUTDOOR_TEMP):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_outdoor_temp_sensor(sens))

    if conf := config.get(CONF_OUTDOOR_COND_TEMP):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_outdoor_cond_temp_sensor(sens))

    # New key or backward-compatible YAML spelling; both expose corrected byte 45.
    for key in (CONF_COMPRESSOR_DISCHARGE_TEMP, CONF_COMPRESSOR_EXHAUST_TEMP):
        if conf := config.get(key):
            sens = await sensor.new_sensor(conf)
            cg.add(var.set_compressor_discharge_temp_sensor(sens))

    if config[CONF_ENABLE_HUMIDITY]:
        if conf := config.get(CONF_INDOOR_HUMIDITY_SETTING):
            sens = await sensor.new_sensor(conf)
            cg.add(var.set_indoor_humidity_setting_sensor(sens))
        if conf := config.get(CONF_INDOOR_HUMIDITY):
            sens = await sensor.new_sensor(conf)
            cg.add(var.set_indoor_humidity_sensor(sens))

    if conf := config.get(CONF_POWER_ON_TIMER_REMAINING):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_power_on_timer_remaining_sensor(sens))
    if conf := config.get(CONF_POWER_OFF_TIMER_REMAINING):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_power_off_timer_remaining_sensor(sens))

    # Built-in text sensor for power status
    if conf := config.get(CONF_POWER_STATUS):
        ts = await text_sensor.new_text_sensor(conf)
        cg.add(var.set_power_status_text(ts))

    if conf := config.get(CONF_DEVICE_CAPABILITIES):
        ts = await text_sensor.new_text_sensor(conf)
        cg.add(var.set_device_capabilities_text(ts))

    if conf := config.get(CONF_DEVICE_TYPE):
        ts = await text_sensor.new_text_sensor(conf)
        cg.add(var.set_device_type_text(ts))

    if conf := config.get(CONF_SOFTWARE_VERSION):
        ts = await text_sensor.new_text_sensor(conf)
        cg.add(var.set_ac_software_version_text(ts))

    if conf := config.get(CONF_PROTOCOL_VERSION):
        ts = await text_sensor.new_text_sensor(conf)
        cg.add(var.set_ac_protocol_version_text(ts))

    if conf := config.get(CONF_AC_FAULT):
        bs = await binary_sensor.new_binary_sensor(conf)
        cg.add(var.set_ac_fault_binary(bs))

    if conf := config.get(CONF_AC_ACTIVE_FAULTS):
        ts = await text_sensor.new_text_sensor(conf)
        cg.add(var.set_ac_active_faults_text(ts))

    if conf := config.get(CONF_POWER_ON_TIMER_ACTIVE):
        bs = await binary_sensor.new_binary_sensor(conf)
        cg.add(var.set_power_on_timer_active_binary(bs))
    if conf := config.get(CONF_POWER_OFF_TIMER_ACTIVE):
        bs = await binary_sensor.new_binary_sensor(conf)
        cg.add(var.set_power_off_timer_active_binary(bs))
    if conf := config.get(CONF_POWER_ON_TIMER_TEXT):
        ts = await text_sensor.new_text_sensor(conf)
        cg.add(var.set_power_on_timer_text(ts))
    if conf := config.get(CONF_POWER_OFF_TIMER_TEXT):
        ts = await text_sensor.new_text_sensor(conf)
        cg.add(var.set_power_off_timer_text(ts))

    # Built-in pipe temperature sensor
    if pipe := config.get(CONF_PIPE_TEMPERATURE):
        sens = await sensor.new_sensor(pipe)
        cg.add(var.set_pipe_sensor(sens))

    # Built-in LED target switch
    if led_sw_conf := config.get(CONF_LED_SWITCH):
        led_sw = await switch.new_switch(led_sw_conf)
        cg.add(var.set_led_switch(led_sw))

    # Optional command sound switch
    if sound_sw_conf := config.get(CONF_SOUND_SWITCH):
        sound_sw = await switch.new_switch(sound_sw_conf)
        cg.add(var.set_sound_switch(sound_sw))

    # Optional last-mode memory switch
    if memory_sw_conf := config.get(CONF_MEMORY_SWITCH):
        memory_sw = await switch.new_switch(memory_sw_conf)
        cg.add(var.set_memory_switch(memory_sw))

    if sleep_program_conf := config.get(CONF_SLEEP_PROGRAM):
        sleep_program = await select.new_select(
            sleep_program_conf,
            options=["Sleep 1 — Hold", "Sleep 2 — Standard", "Sleep 3 — Wake Cool", "Sleep 4 — Steady"],
        )
        cg.add(var.set_sleep_program_select(sleep_program))

    # New memory diagnostics sensors (optional)
    if conf := config.get(CONF_HEAP_FREE):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_heap_free_sensor(sens))

    if conf := config.get(CONF_HEAP_TOTAL):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_heap_total_sensor(sens))

    if conf := config.get(CONF_HEAP_USED):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_heap_used_sensor(sens))

    if conf := config.get(CONF_HEAP_MIN_FREE):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_heap_min_free_sensor(sens))

    if conf := config.get(CONF_HEAP_MAX_ALLOC):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_heap_max_alloc_sensor(sens))

    if conf := config.get(CONF_HEAP_FRAGMENTATION):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_heap_fragmentation_sensor(sens))

    if conf := config.get(CONF_PSRAM_TOTAL):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_psram_total_sensor(sens))

    if conf := config.get(CONF_PSRAM_FREE):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_psram_free_sensor(sens))

IFEEL_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_ID): cv.use_id(ACHIClimate),
        cv.Required(CONF_TEMPERATURE): cv.templatable(cv.float_),
        cv.Optional(CONF_ENABLED, default=True): cv.templatable(cv.boolean),
    }
)


@automation.register_action(
    "ac_hi.ifeel",
    ACHIIFeelAction,
    IFEEL_SCHEMA,
    synchronous=True,
)
async def ifeel_to_code(config, action_id, template_arg, args):
    parent = await cg.get_variable(config[CONF_ID])
    var = cg.new_Pvariable(action_id, template_arg, parent)
    template_ = await cg.templatable(config[CONF_TEMPERATURE], args, cg.float_)
    cg.add(var.set_temperature(template_))
    template_ = await cg.templatable(config[CONF_ENABLED], args, bool)
    cg.add(var.set_enabled(template_))
    return var

