#ifndef ICM_EEPROM_KEYS_H_
#define ICM_EEPROM_KEYS_H_

/* Released namespace: permanently reserved and never reassigned. */
#define STM32_EEP_NS_RETIRED_ICM42670_G4    0x1002u
#define STM32_EEP_NS_ICM42688_C5            0x1008u
#ifndef STM32_EEP_NS_ICM
#define STM32_EEP_NS_ICM                    STM32_EEP_NS_ICM42688_C5
#endif
/* Deprecated source-compatibility alias for released firmware. */
#define STM32_EEP_NS_ICM_42670              STM32_EEP_NS_RETIRED_ICM42670_G4

#define STM32_EEP_ICM_GYRO_LPF_CUTOFF_HZ    0x0001u
#define STM32_EEP_ICM_ACCEL_CALIBRATION     0x0002u
#define STM32_EEP_ICM_ORIENTATION_GYRO_SOURCE 0x0003u
#define STM32_EEP_ICM_GYRO_CALIBRATION      0x0004u
/* Released by firmware <=46. Never reinterpret this historical LVL1 key. */
#define STM32_EEP_ICM_LEVEL_CALIBRATION     0x0005u
#define STM32_EEP_ICM_MOUNT_ALIGNMENT       0x0006u
#define STM32_EEP_ICM_MANUAL_TRIM           0x0007u
/* Pending multi-record restore; factory reset deliberately removes this key. */
#define STM32_EEP_ICM_CAL_RESTORE_PENDING   0x0008u
/* Explicit sensor edits suppress retained fallback until factory reset. */
#define STM32_EEP_ICM_CAL_FALLBACK_BLOCK    0x0009u
/* Explicit backup survives resets of STM32_EEP_NS_ICM, but not chip erase. */
#define STM32_EEP_NS_IMU_CAL_BACKUP         0x1009u
#define STM32_EEP_IMU_CAL_BACKUP            0x0001u

#endif
