#pragma once
#include <cstdint>
#include <cstddef>

// Máscara de estado por muestra (SensorSample_t::flags)
constexpr uint8_t FLAG_INVERTED_LINE = (1U << 0); // Línea blanca sobre fondo negro detectada
constexpr uint8_t FLAG_WIN_ACTIVE    = (1U << 1); // Ventana de huella abierta
constexpr uint8_t FLAG_WIN_START     = (1U << 2); // Flanco de entrada (centrales qtr_front)
constexpr uint8_t FLAG_WIN_END       = (1U << 3); // Flanco de salida (centrales qtr_front)
constexpr uint8_t FLAG_MULTI_BRANCH  = (1U << 4); // Posible bifurcación/intersección Grado 3
constexpr uint8_t FLAG_LINE_LOST     = (1U << 5); // Sin lectura válida (ej. línea discontinua)

// Estados de la máquina operativa del firmware de entrenamiento
enum class TrainerState : uint8_t {
    BOOT_INIT = 0,
    CALIBRATING_QTR,
    READY_IDLE,
    ARMED_WAIT_MARK,
    RUNNING_CAPTURE,
    DUMPING_USB,
    FAULT_ERROR
};

// Metadatos de sesión enviados como cabecera antes del bloque binario de muestras
#pragma pack(push, 1)
typedef struct {
    uint32_t magic;              // 0x434C5033 ("CLP3")
    uint16_t version;            // 1
    uint16_t sample_size;        // sizeof(SensorSample_t) = 54
    uint32_t sample_count;       // Total de muestras válidas grabadas
    uint32_t sample_rate_hz;     // 250
    uint16_t cal_front_min[8];   // Calibración blanco QTR delantero
    uint16_t cal_front_max[8];   // Calibración negro QTR delantero
    uint16_t cal_rear_min[8];    // Calibración blanco QTR trasero
    uint16_t cal_rear_max[8];    // Calibración negro QTR trasero
    int16_t  base_pwm;           // Velocidad base configurada en la pasada
    uint8_t  tile_grade_hint;    // Opcional: 1, 2 o 3 (0 si no se especifica)
    uint8_t  reserved;
} SessionHeader_t;

// Paquete individual de telemetría (54 bytes exactos)
typedef struct {
    uint32_t timestamp_us;       // Bytes 0..3:   Tiempo desde arranque en us
    uint16_t window_id;          // Bytes 4..5:   ID incremental de huella capturada
    uint16_t qtr_front[8];       // Bytes 6..21:  Lecturas normalizadas 0..1000 delantero
    uint16_t qtr_rear[8];        // Bytes 22..37: Lecturas normalizadas 0..1000 trasero
    int16_t  enc_left_ticks;     // Bytes 38..39: Delta ticks encoder izquierdo
    int16_t  enc_right_ticks;    // Bytes 40..41: Delta ticks encoder derecho
    int16_t  gyro_z_raw;         // Bytes 42..43: Vel. angular yaw cruda MPU6050
    int16_t  accel_x_raw;        // Bytes 44..45: Aceleración longitudinal cruda
    int16_t  accel_y_raw;        // Bytes 46..47: Aceleración lateral cruda
    int16_t  pwm_left;           // Bytes 48..49: PWM aplicado motor izquierdo (-255..255)
    int16_t  pwm_right;          // Bytes 50..51: PWM aplicado motor derecho (-255..255)
    uint8_t  flags;              // Byte 52:      Bits de estado
    uint8_t  reserved;           // Byte 53:      Alineación a 54 bytes
} SensorSample_t;
#pragma pack(pop)

static_assert(sizeof(SensorSample_t) == 54, "SensorSample_t debe ser exactamente 54 bytes");