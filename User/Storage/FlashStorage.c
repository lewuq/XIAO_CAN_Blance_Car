/** Power-loss tolerant parameter journal in the two reserved Flash pages. */
#include "FlashStorage.h"
#include "app_types.h"
#include "main.h"
#include <stddef.h>
#include <string.h>

#define FLASH_PAGE_SIZE_BYTES 1024u
#define JOURNAL_OFFSET        128u
#define LEGACY_PARAM_VERSION  0x00010001u
#define JOURNAL_COMMITTED     0x4D465332u

typedef struct
{
    uint32_t sequence;
    MotorParams params;
    DeviceConfig config;
    uint32_t checksum;
    uint32_t commit;
} FlashImage;

#define JOURNAL_SLOTS ((FLASH_PAGE_SIZE_BYTES - JOURNAL_OFFSET) / sizeof(FlashImage))

_Static_assert(sizeof(MotorParams) == 60u, "MotorParams disk layout");
_Static_assert(sizeof(DeviceConfig) == 16u, "DeviceConfig disk layout");
_Static_assert((sizeof(FlashImage) % sizeof(uint32_t)) == 0u, "Flash word alignment");

static const uint32_t pages[2] = {FLASH_PARAM_ADDR, FLASH_CONFIG_ADDR};

static uint32_t flash_checksum(const void *data, size_t bytes)
{
    const unsigned char *next = data;
    uint32_t checksum = 0x811C9DC5u;
    for (size_t offset = 0u; offset < bytes; offset += sizeof(uint32_t))
    {
        uint32_t word;
        memcpy(&word, next + offset, sizeof(word));
        checksum = (checksum ^ word) * 16777619u;
    }
    return checksum;
}

static const FlashImage *slot_at(uint32_t page, size_t index)
{
    return (const FlashImage *)(uintptr_t)(page + JOURNAL_OFFSET + index * sizeof(FlashImage));
}

static uint8_t image_valid(const FlashImage *image)
{
    return ((image->commit == JOURNAL_COMMITTED) &&
            (image->params.version == FLASH_PARAM_VERSION) &&
            (image->config.version == FLASH_CONFIG_VERSION) &&
            (image->checksum == flash_checksum(image, offsetof(FlashImage, checksum)))) ? 1u : 0u;
}

static const FlashImage *latest_image(uint32_t *active_page)
{
    const FlashImage *latest = NULL;
    for (size_t page = 0u; page < 2u; page++)
    {
        for (size_t i = 0u; i < JOURNAL_SLOTS; i++)
        {
            const FlashImage *image = slot_at(pages[page], i);
            if (image_valid(image) != 0u)
            {
                /* Any two retained generations differ by far less than half the sequence space. */
                if ((latest == NULL) ||
                    ((image->sequence != latest->sequence) &&
                     ((image->sequence - latest->sequence) < 0x80000000u)))
                {
                    latest = image;
                    *active_page = pages[page];
                }
            }
        }
    }
    return latest;
}

static const FlashImage *blank_slot(uint32_t page)
{
    for (size_t i = 0u; i < JOURNAL_SLOTS; i++)
    {
        const FlashImage *slot = slot_at(page, i);
        const unsigned char *bytes = (const unsigned char *)slot;
        size_t offset = 0u;
        while ((offset < sizeof(*slot)) && (bytes[offset] == 0xFFu))
        {
            offset++;
        }
        if (offset == sizeof(*slot))
        {
            return slot;
        }
    }
    return NULL;
}

static int erase_page(uint32_t address)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t failed_page;
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = address;
    erase.NbPages = 1u;
    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return -1;
    }
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPERR);
    HAL_StatusTypeDef result = HAL_FLASHEx_Erase(&erase, &failed_page);
    HAL_FLASH_Lock();
    return (result == HAL_OK) ? 0 : -1;
}

static int write_image(const FlashImage *target, const FlashImage *image)
{
    const unsigned char *next = (const unsigned char *)image;
    uint32_t address = (uint32_t)(uintptr_t)target;
    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return -1;
    }
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPERR);
    /* Program commit last. A failed write leaves the previous image intact. */
    for (size_t offset = 0u; offset < sizeof(*image); offset += sizeof(uint32_t))
    {
        uint32_t word;
        memcpy(&word, next + offset, sizeof(word));
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, address + (uint32_t)offset, word) != HAL_OK)
        {
            HAL_FLASH_Lock();
            return -1;
        }
    }
    HAL_FLASH_Lock();
    return (memcmp(target, image, sizeof(*image)) == 0) ? 0 : -1;
}

void Flash_LoadDefaults(MotorParams *params, DeviceConfig *config)
{
    if (params != NULL)
    {
        memset(params, 0, sizeof(*params));
        params->magic = FLASH_STORAGE_MAGIC;
        params->version = FLASH_PARAM_VERSION;
        params->pole_pairs = MOTOR_POLE_PAIRS_DEFAULT;
        params->voltage_limit = MOTOR_VOLTAGE_LIMIT;
        params->velocity_limit = MOTOR_VELOCITY_LIMIT;
        params->ratchet_step = APP_RATCHET_STEP_DEFAULT;
        params->ratchet_stiffness = APP_RATCHET_STIFFNESS;
        params->ratchet_damping = APP_RATCHET_DAMPING;
        params->vel_kp = APP_VEL_KP_DEFAULT;
        params->vel_ki = APP_VEL_KI_DEFAULT;
        params->pos_kp = APP_POS_KP_DEFAULT;
    }

    if (config != NULL)
    {
        memset(config, 0, sizeof(*config));
        config->magic = FLASH_STORAGE_MAGIC;
        config->version = FLASH_CONFIG_VERSION;
        config->node_id = CAN_NODE_ID_DEFAULT;
        config->legacy_enable = CAN_PROTO_LEGACY_ENABLE;
    }
}

static int read_legacy_params(MotorParams *params)
{
    memcpy(params, (const void *)(uintptr_t)FLASH_PARAM_ADDR, sizeof(*params));
    if ((params->magic != FLASH_STORAGE_MAGIC) ||
        (params->version != LEGACY_PARAM_VERSION) ||
        (params->checksum != flash_checksum(params, offsetof(MotorParams, checksum))))
    {
        return -1;
    }

    /* Previous builds could persist a false valid direction or an offset
     * using the old angle convention. Keep tuning, require re-alignment. */
    params->version = FLASH_PARAM_VERSION;
    params->sensor_direction = 0;
    params->zero_electric_angle = 0.0f;
    params->sensor_offset = 0.0f;
    return 0;
}

static int read_legacy_config(DeviceConfig *config)
{
    memcpy(config, (const void *)(uintptr_t)FLASH_CONFIG_ADDR, sizeof(*config));
    return ((config->magic == FLASH_STORAGE_MAGIC) &&
            (config->version == FLASH_CONFIG_VERSION) &&
            (config->checksum == flash_checksum(config, offsetof(DeviceConfig, checksum)))) ? 0 : -1;
}

int Flash_ReadMotorParams(MotorParams *params)
{
    if (params == NULL)
    {
        return -1;
    }
    uint32_t page;
    const FlashImage *latest = latest_image(&page);
    if (latest == NULL)
    {
        return read_legacy_params(params);
    }
    *params = latest->params;
    return 0;
}

int Flash_ReadDeviceConfig(DeviceConfig *config)
{
    if (config == NULL)
    {
        return -1;
    }
    uint32_t page;
    const FlashImage *latest = latest_image(&page);
    if (latest == NULL)
    {
        return read_legacy_config(config);
    }
    *config = latest->config;
    return 0;
}

int Flash_SaveSettings(const MotorParams *params, const DeviceConfig *config)
{
    uint32_t active_page = pages[0];
    const FlashImage *latest = latest_image(&active_page);
    FlashImage updated;

    if (latest == NULL)
    {
        if (read_legacy_params(&updated.params) != 0)
        {
            Flash_LoadDefaults(&updated.params, NULL);
        }
        if (read_legacy_config(&updated.config) != 0)
        {
            Flash_LoadDefaults(NULL, &updated.config);
        }
        updated.sequence = 0u;
    }
    else
    {
        updated = *latest;
        updated.sequence++;
    }

    if (params != NULL)
    {
        updated.params = *params;
    }
    if (config != NULL)
    {
        updated.config = *config;
    }
    updated.params.magic = FLASH_STORAGE_MAGIC;
    updated.params.version = FLASH_PARAM_VERSION;
    updated.params.checksum = flash_checksum(&updated.params, offsetof(MotorParams, checksum));
    updated.config.magic = FLASH_STORAGE_MAGIC;
    updated.config.version = FLASH_CONFIG_VERSION;
    updated.config.checksum = flash_checksum(&updated.config, offsetof(DeviceConfig, checksum));

    if ((latest != NULL) &&
        (memcmp(&latest->params, &updated.params, sizeof(updated.params)) == 0) &&
        (memcmp(&latest->config, &updated.config, sizeof(updated.config)) == 0))
    {
        return 0;
    }

    const FlashImage *target = blank_slot(active_page);
    if (target == NULL)
    {
        uint32_t other_page = (active_page == pages[0]) ? pages[1] : pages[0];
        target = blank_slot(other_page);
        if ((target == NULL) && (latest != NULL) && (erase_page(other_page) == 0))
        {
            target = slot_at(other_page, 0u);
        }
        if (target == NULL)
        {
            return -1;
        }
    }

    updated.checksum = flash_checksum(&updated, offsetof(FlashImage, checksum));
    updated.commit = JOURNAL_COMMITTED;
    return write_image(target, &updated);
}

int Flash_SaveMotorParams(const MotorParams *params)
{
    return (params != NULL) ? Flash_SaveSettings(params, NULL) : -1;
}

int Flash_SaveDeviceConfig(const DeviceConfig *config)
{
    return (config != NULL) ? Flash_SaveSettings(NULL, config) : -1;
}
