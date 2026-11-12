/* SPDX-License-Identifier: MIT */
#ifndef AFK_V2_H
#define AFK_V2_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* Original implementation of the macOS 27 AFKEPV2 wire layout.
 * Source: private kernelcache DISASM, AFKEPV2::handlePacket and
 * AFKEPInterfaceV2::handleMessage; verified against the DCP announcement.
 * The first byte is a packet sequence, not an EPIC version.
 */
struct afk_v2_header {
    uint8_t sequence, reserved;
    uint16_t interface_id;
    uint32_t length;
} __attribute__((packed));

struct afk_v2_interface_header {
    uint64_t timestamp;
    uint8_t type, category, flags;
    uint8_t reserved[5];
} __attribute__((packed));

struct afk_v2_view {
    struct afk_v2_header header;
    struct afk_v2_interface_header interface;
    const uint8_t *payload;
    size_t payload_size;
};

struct afk_v2_command_header {
    uint8_t flags, sequence;
    uint16_t reserved;
    uint32_t value; /* Request: response capacity. Reply: return code. */
} __attribute__((packed));

static inline bool afk_v2_decode(const void *data, size_t size, struct afk_v2_view *out)
{
    if (!data || !out || size < sizeof(out->header) + sizeof(out->interface))
        return false;
    memcpy(&out->header, data, sizeof(out->header));
    if (!out->header.interface_id || out->header.length != size - sizeof(out->header))
        return false; /* Fragment reassembly is not implemented. */
    memcpy(&out->interface, (const uint8_t *)data + sizeof(out->header),
           sizeof(out->interface));
    if (out->interface.category > 2)
        return false;
    out->payload = (const uint8_t *)data + sizeof(out->header) + sizeof(out->interface);
    out->payload_size = size - sizeof(out->header) - sizeof(out->interface);
    return true;
}

static inline bool afk_v2_encode_command(void *output, size_t capacity, uint16_t interface_id,
                                         uint8_t type, uint8_t sequence, const void *input,
                                         size_t input_size, uint32_t response_capacity,
                                         size_t *output_size)
{
    const size_t prefix = sizeof(struct afk_v2_header) +
                          sizeof(struct afk_v2_interface_header) +
                          sizeof(struct afk_v2_command_header);
    if (!output || !output_size || !interface_id || (input_size && !input) ||
        capacity < prefix || input_size > capacity - prefix || input_size > UINT32_MAX - prefix)
        return false;
    struct afk_v2_header h = {sequence, 0, interface_id, prefix + input_size - sizeof(h)};
    struct afk_v2_interface_header i = {.type = type, .category = 1};
    struct afk_v2_command_header c = {.sequence = sequence, .value = response_capacity};
    uint8_t *p = output;
    memcpy(p, &h, sizeof(h));
    memcpy(p + sizeof(h), &i, sizeof(i));
    memcpy(p + sizeof(h) + sizeof(i), &c, sizeof(c));
    if (input_size)
        memcpy(p + prefix, input, input_size);
    *output_size = prefix + input_size;
    return true;
}

static inline bool afk_v2_decode_reply(const struct afk_v2_view *view, uint16_t interface_id,
                                       uint8_t type, uint8_t sequence,
                                       struct afk_v2_command_header *header,
                                       const uint8_t **payload, size_t *size)
{
    if (!view || !header || !payload || !size || view->header.interface_id != interface_id ||
        view->interface.category != 2 || view->interface.type != type ||
        view->payload_size < sizeof(*header))
        return false;
    memcpy(header, view->payload, sizeof(*header));
    if (header->flags & 1 || header->sequence != sequence)
        return false; /* DMA reply descriptors require separate validation. */
    *payload = view->payload + sizeof(*header);
    *size = view->payload_size - sizeof(*header);
    return true;
}
#endif
