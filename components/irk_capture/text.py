"""Text input platform for IRK Capture component."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text

from . import (
    BLE_NAME_MAX_LEN,
    CONF_BLE_NAME,
    CONF_IRK_CAPTURE_ID,
    KEYBOARD_DEFAULT_NAME,
    IRKCaptureComponent,
    header_constant,
    irk_capture_ns,
)

CONF_NEXT_CAPTURE_LABEL = "next_capture_label"

IRKCaptureText = irk_capture_ns.class_("IRKCaptureText", text.Text)
IRKCaptureLabelText = irk_capture_ns.class_("IRKCaptureLabelText", text.Text)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_IRK_CAPTURE_ID): cv.use_id(IRKCaptureComponent),
        cv.Optional(CONF_BLE_NAME): text.text_schema(IRKCaptureText),
        # Label consumed once by the next capture or deliberate re-pair.
        cv.Optional(CONF_NEXT_CAPTURE_LABEL): text.text_schema(
            IRKCaptureLabelText, entity_category="config"
        ),
    }
)


async def to_code(config):
    """Generate code for text inputs."""
    parent = await cg.get_variable(config[CONF_IRK_CAPTURE_ID])

    if CONF_BLE_NAME in config:
        # Long enough for the Keyboard default name; the device trims any other
        # name to BLE_NAME_MAX_LEN. Without a limit Home Assistant accepts 255.
        txt = await text.new_text(
            config[CONF_BLE_NAME],
            max_length=max(BLE_NAME_MAX_LEN, len(KEYBOARD_DEFAULT_NAME)),
        )
        cg.add(parent.set_ble_name_text(txt))

    if CONF_NEXT_CAPTURE_LABEL in config:
        txt = await text.new_text(
            config[CONF_NEXT_CAPTURE_LABEL],
            # The firmware trims a label to this length, so offer the same limit.
            max_length=header_constant("irk_capture.h", "CAPTURE_LABEL_MAX_LEN"),
        )
        cg.add(parent.set_next_capture_label_text(txt))
