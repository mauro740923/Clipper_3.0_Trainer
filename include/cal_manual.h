#pragma once
#include <cstdint>
#include "telemetry_types.h"

namespace cal_manual {

struct CalData {
    uint32_t magic;
    uint16_t front_min[8];
    uint16_t front_max[8];
    uint16_t rear_min[8];
    uint16_t rear_max[8];
};

// Carga calibración previa desde NVS (Flash). Devuelve true si es válida.
bool load_from_nvs();

// Guarda la calibración actual de sensors_mux en NVS.
bool save_current_to_nvs();

// Borra la calibración guardada en NVS.
void clear_nvs();

// Ejecuta calibración manual (motores detenidos) durante duration_ms y guarda en NVS.
bool run_manual_calibration(uint32_t duration_ms, uint8_t settle_us);

// Copia los rangos cargados/activos a la cabecera de sesión.
void fill_header(SessionHeader_t &hdr);

} // namespace cal_manual