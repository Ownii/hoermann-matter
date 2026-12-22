// Matter window covering and light <-> HCP engine.
#pragma once

#include <cstdint>

#include <esp_matter.h>

// Attribute callback for node::create(). Ignores everything until matter_door_init().
esp_err_t matter_door_on_attribute(esp_matter::attribute::callback_type_t type, uint16_t endpoint_id,
                                   uint32_t cluster_id, uint32_t attribute_id, esp_matter_attr_val_t *val, void *);

// Call after esp_matter::start(): while starting, Matter restores and changes OnOff by itself, and
// that must not reach the lamp.
void matter_door_init(uint16_t cover_endpoint, uint16_t light_endpoint);
