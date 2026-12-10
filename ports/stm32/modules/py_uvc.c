/*
 * SPDX-License-Identifier: MIT
 * OpenMV N6 high-speed USB MJPEG capture.
 */
#include "py/runtime.h"

#if CFG_TUD_VIDEO
#include <string.h>
#include "tusb.h"
#include "device/usbd_pvt.h"
#include "shared/tinyusb/mp_usbd.h"
#include "imlib.h"
#include "omv_common.h"
#include "py_image.h"

enum {
    FRAME_WIDTH = 1280,
    FRAME_HEIGHT = 800,
    FRAME_RATE = 30,
    FRAME_INTERVAL = 10000000 / FRAME_RATE, // UVC units are 100 ns.
    MAX_FRAME_SIZE = FRAME_WIDTH * FRAME_HEIGHT * 2,
    PACKET_SIZE = 512, // High-speed bulk.
    VIDEO_CONTROL = USBD_ITF_BUILTIN_MAX,
    VIDEO_STREAM = VIDEO_CONTROL + 1,
    VIDEO_EP = TUSB_DIR_IN_MASK | USBD_EP_BUILTIN_MAX,
};

static const uint8_t video_descriptors[] = {
    TUD_VIDEO_DESC_IAD(VIDEO_CONTROL, 2, 0),
    TUD_VIDEO_DESC_STD_VC(VIDEO_CONTROL, 0, 0),
    TUD_VIDEO_DESC_CS_VC(0x0150, TUD_VIDEO_DESC_CAMERA_TERM_LEN + TUD_VIDEO_DESC_OUTPUT_TERM_LEN,
                         48000000, VIDEO_STREAM),
    TUD_VIDEO_DESC_CAMERA_TERM(1, 0, 0, 0, 0, 0, 0),
    TUD_VIDEO_DESC_OUTPUT_TERM(2, VIDEO_TT_STREAMING, 0, 1, 0),
    TUD_VIDEO_DESC_STD_VS(VIDEO_STREAM, 0, 1, 0),
    TUD_VIDEO_DESC_CS_VS_INPUT(1, TUD_VIDEO_DESC_CS_VS_FMT_MJPEG_LEN + TUD_VIDEO_DESC_CS_VS_FRM_MJPEG_CONT_LEN,
                              VIDEO_EP, 0, 2, 0, 0, 0, 0),
    TUD_VIDEO_DESC_CS_VS_FMT_MJPEG(1, 1, 0, 1, 0, 0, 0, 0),
    TUD_VIDEO_DESC_CS_VS_FRM_MJPEG_CONT(1, 0, FRAME_WIDTH, FRAME_HEIGHT, 1, MAX_FRAME_SIZE * FRAME_RATE * 8,
                                        MAX_FRAME_SIZE, FRAME_INTERVAL, FRAME_INTERVAL, FRAME_INTERVAL, 1),
    TUD_VIDEO_DESC_EP_BULK(VIDEO_EP, PACKET_SIZE, 0),
};

// Append to MicroPython's native CDC/MSC configuration. Runtime USBDevice
// configurations still own their descriptors and endpoint numbering.
static uint8_t hs_config[MP_USBD_BUILTIN_DESC_CFG_LEN + sizeof(video_descriptors)];
static uint8_t fs_config[MP_USBD_BUILTIN_DESC_CFG_LEN];

static const uint8_t *builtin_configuration(bool high_speed, uint8_t descriptor_type) {
    uint8_t *config = high_speed ? hs_config : fs_config;
    memcpy(config, mp_usbd_builtin_desc_cfg, MP_USBD_BUILTIN_DESC_CFG_LEN);
    config[1] = descriptor_type;
    if (high_speed) {
        config[2] = (uint8_t) sizeof(hs_config);
        config[3] = sizeof(hs_config) >> 8;
        config[4] += 2;
        memcpy(config + sizeof(fs_config), video_descriptors, sizeof(video_descriptors));
    } else {
        // Keep CDC and mass storage usable through a full-speed hub.
        for (uint8_t *d = config; d < config + sizeof(fs_config); d += d[0]) {
            if (d[1] == TUSB_DESC_ENDPOINT && (d[3] & 3) == TUSB_XFER_BULK) {
                d[4] = 64;
                d[5] = 0;
            }
        }
    }
    return config;
}

const uint8_t *__real_tud_descriptor_configuration_cb(uint8_t index);
const uint8_t *__wrap_tud_descriptor_configuration_cb(uint8_t index) {
    const uint8_t *config = __real_tud_descriptor_configuration_cb(index);
    if (config != mp_usbd_builtin_desc_cfg || MP_STATE_VM(usbd) != MP_OBJ_NULL) {
        return config;
    }
    return builtin_configuration(tud_speed_get() == TUSB_SPEED_HIGH, TUSB_DESC_CONFIGURATION);
}

const uint8_t *tud_descriptor_other_speed_configuration_cb(uint8_t index) {
    if (index || MP_STATE_VM(usbd) != MP_OBJ_NULL) {
        return NULL;
    }
    return builtin_configuration(tud_speed_get() != TUSB_SPEED_HIGH, TUSB_DESC_OTHER_SPEED_CONFIG);
}

// The encoder writes the free slot while TinyUSB drains the last submission.
// Both ends of each slot land on cache-line boundaries for VC8000 DMA.
static OMV_ATTR_SEC_ALIGN(uint8_t frames[2][MAX_FRAME_SIZE], ".uvc_frame", OMV_DMA_ALIGNMENT);
_Static_assert(MAX_FRAME_SIZE % OMV_DMA_ALIGNMENT == 0, "UVC frame slots must be DMA aligned");
static unsigned free_slot;
static uint32_t pending_size;
static uint32_t stream_epoch;
static bool encoding;
static uint32_t payload_size;
static bool needs_zlp;

static void discard_pending_frame(void) {
    ++stream_epoch;
    pending_size = 0;
}

// Linux uvcvideo and Windows stop a bulk stream by clearing ENDPOINT_HALT.
// TinyUSB clears the data toggle, but its DWC2 driver only flushes an active
// IN FIFO when disabling/stalling the endpoint. Drop that old payload too.
static void stop_stream(uint8_t rhport) {
    discard_pending_frame();
    payload_size = 0;
    needs_zlp = false;
    usbd_edpt_stall(rhport, VIDEO_EP);
    usbd_edpt_clear_stall(rhport, VIDEO_EP);
    usbd_edpt_release(rhport, VIDEO_EP); // Cancellation bypasses the normal transfer completion.
}

bool __real_videod_control_xfer_cb(uint8_t rhport, uint8_t stage, const tusb_control_request_t *req);
bool __wrap_videod_control_xfer_cb(uint8_t rhport, uint8_t stage, const tusb_control_request_t *req) {
    if (req->bmRequestType == 0x02 && req->bRequest == TUSB_REQ_CLEAR_FEATURE &&
        req->wValue == TUSB_REQ_FEATURE_EDPT_HALT && req->wIndex == VIDEO_EP) {
        if (stage == CONTROL_STAGE_SETUP) {
            stop_stream(rhport);
        }
        return true; // TinyUSB acknowledges this standard endpoint request.
    }
    return __real_videod_control_xfer_cb(rhport, stage, req);
}

bool __real_videod_xfer_cb(uint8_t rhport, uint8_t ep, xfer_result_t result, uint32_t len);
bool __wrap_videod_xfer_cb(uint8_t rhport, uint8_t ep, xfer_result_t result, uint32_t len) {
    // A completion already queued before the host stopped must not resubmit
    // a fragment of the previous frame.
    return !payload_size || __real_videod_xfer_cb(rhport, ep, result, len);
}

int tud_video_commit_cb(uint_fast8_t ctl, uint_fast8_t stm, const video_probe_and_commit_control_t *params) {
    if (params->dwMaxPayloadTransferSize <= sizeof(tusb_video_payload_header_t)) {
        return VIDEO_ERROR_INVALID_VALUE_WITHIN_RANGE;
    }
    if (usbd_edpt_busy(0, VIDEO_EP)) {
        // Some hosts re-commit without explicitly stopping the previous stream.
        stop_stream(0);
    }
    discard_pending_frame();
    payload_size = params->dwMaxPayloadTransferSize;
    needs_zlp = false;
    return VIDEO_ERROR_NONE;
}

void tud_video_frame_xfer_complete_cb(uint_fast8_t ctl, uint_fast8_t stm) {
    if (needs_zlp) {
        // A short final payload ending on a packet boundary needs an empty
        // packet. Otherwise the host joins it to the start of the next frame.
        needs_zlp = false;
        if (usbd_edpt_claim(0, VIDEO_EP)) {
            usbd_edpt_xfer(0, VIDEO_EP, NULL, 0, false);
        }
    }
}

static bool host_streaming(void) {
    return payload_size && tud_ready() && tud_video_n_streaming(0, 0);
}

static mp_obj_t uvc_streaming(void) {
    return mp_obj_new_bool(host_streaming());
}
static MP_DEFINE_CONST_FUN_OBJ_0(uvc_streaming_obj, uvc_streaming);

// The caller has checked that TinyUSB is ready. A successful submission
// borrows this slot until completion. Only then may a second submission
// transfer ownership of the other slot and make this one writable again.
static bool submit_frame(size_t size) {
    size_t header = sizeof(tusb_video_payload_header_t);
    size_t last_payload = header + 1 + (size - 1) % (payload_size - header);
    needs_zlp = last_payload < payload_size && last_payload % PACKET_SIZE == 0;
    if (!tud_video_n_frame_xfer(0, 0, frames[free_slot], size)) {
        needs_zlp = false;
        return false;
    }
    free_slot ^= 1;
    pending_size = 0;
    return true;
}

static mp_obj_t uvc_send(mp_obj_t obj) {
    image_t *image = py_image_cobj(obj);
    if (image->pixfmt != PIXFORMAT_JPEG || image->w != FRAME_WIDTH || image->h != FRAME_HEIGHT) {
        mp_raise_ValueError(MP_ERROR_TEXT("expected a 1280x800 JPEG image"));
    }
    if (!image->size || image->size > MAX_FRAME_SIZE) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid JPEG frame size"));
    }
    if (encoding || !host_streaming() || usbd_edpt_busy(0, VIDEO_EP)) {
        return mp_const_false;
    }
    pending_size = 0;
    memcpy(frames[free_slot], image->data, image->size);
    return mp_obj_new_bool(submit_frame(image->size));
}
static MP_DEFINE_CONST_FUN_OBJ_1(uvc_send_obj, uvc_send);

static void finish_encoding(void *unused) {
    encoding = false;
}

static mp_obj_t uvc_encode(mp_obj_t obj, mp_obj_t quality_obj) {
    image_t *image = py_image_cobj(obj);
    int quality = mp_obj_get_int(quality_obj);
    if (image->pixfmt != PIXFORMAT_RGB565 || image->w != FRAME_WIDTH || image->h != FRAME_HEIGHT) {
        mp_raise_ValueError(MP_ERROR_TEXT("expected a 1280x800 RGB565 image"));
    }
    if (quality < 1 || quality > 100) {
        mp_raise_ValueError(MP_ERROR_TEXT("quality must be 1 to 100"));
    }
    if (encoding) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("UVC encoder is busy"));
    }
    pending_size = 0;
    if (!host_streaming()) {
        return MP_OBJ_NEW_SMALL_INT(0);
    }

    // VC8000's wait loop services scheduled USB and Python callbacks. Keep
    // this slot private until encode returns, including across exceptions.
    uint32_t epoch = stream_epoch;
    image_t dst = { .data = frames[free_slot], .size = MAX_FRAME_SIZE, .pixfmt = PIXFORMAT_JPEG };
    nlr_jump_callback_node_t cleanup;
    nlr_push_jump_callback(&cleanup, finish_encoding);
    encoding = true;
    int result = jpeg_compress(image, &dst, quality, JPEG_SUBSAMPLING_420);
    nlr_pop_jump_callback(true);
    if (result || !dst.size || dst.size > MAX_FRAME_SIZE) {
        mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("UVC JPEG compression failed"));
    }
    // A new COMMIT could arrive while the encoder was running.
    if (epoch == stream_epoch && host_streaming()) {
        pending_size = dst.size;
    }
    return MP_OBJ_NEW_SMALL_INT(pending_size);
}
static MP_DEFINE_CONST_FUN_OBJ_2(uvc_encode_obj, uvc_encode);

static mp_obj_t uvc_send_encoded(void) {
    if (!pending_size || !host_streaming()) {
        pending_size = 0;
        return mp_const_none;
    }
    if (usbd_edpt_busy(0, VIDEO_EP)) {
        return mp_const_false;
    }
    return mp_obj_new_bool(submit_frame(pending_size));
}
static MP_DEFINE_CONST_FUN_OBJ_0(uvc_send_encoded_obj, uvc_send_encoded);

static const mp_rom_map_elem_t uvc_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_uvc) },
    { MP_ROM_QSTR(MP_QSTR_streaming), MP_ROM_PTR(&uvc_streaming_obj) },
    { MP_ROM_QSTR(MP_QSTR_send), MP_ROM_PTR(&uvc_send_obj) },
    { MP_ROM_QSTR(MP_QSTR_encode), MP_ROM_PTR(&uvc_encode_obj) },
    { MP_ROM_QSTR(MP_QSTR_send_encoded), MP_ROM_PTR(&uvc_send_encoded_obj) },
};
static MP_DEFINE_CONST_DICT(uvc_globals, uvc_globals_table);
const mp_obj_module_t uvc_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *) &uvc_globals,
};
MP_REGISTER_MODULE(MP_QSTR_uvc, uvc_module);
#endif
