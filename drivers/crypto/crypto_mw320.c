#define DT_DRV_COMPAT nxp_mw320_aes

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/crypto/crypto.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/util.h>

/* AES register offsets */
#define AES_CTRL1_OFF 0x00U
#define AES_CTRL2_OFF 0x04U
#define AES_STATUS_OFF 0x08U
#define AES_ASTR_LEN_OFF 0x0CU
#define AES_MSTR_LEN_OFF 0x10U
#define AES_STR_IN_OFF 0x14U
#define AES_IV0_OFF 0x18U
#define AES_KEY0_OFF 0x28U
#define AES_STR_OUT_OFF 0x48U
#define AES_OV0_OFF 0x4CU
#define AES_IMR_OFF 0x60U
#define AES_IRSR_OFF 0x64U
#define AES_ICR_OFF 0x68U

/* CTRL1 fields */
#define AES_CTRL1_START BIT(0)
#define AES_CTRL1_OUT_MSG BIT(4)
#define AES_CTRL1_KEY_SIZE_SHIFT 10U
#define AES_CTRL1_KEY_SIZE_MASK (0x3U << AES_CTRL1_KEY_SIZE_SHIFT)
#define AES_CTRL1_MIC_LEN_SHIFT 12U
#define AES_CTRL1_MIC_LEN_MASK (0x3U << AES_CTRL1_MIC_LEN_SHIFT)
#define AES_CTRL1_OUT_MIC BIT(14)
#define AES_CTRL1_DECRYPT BIT(15)
#define AES_CTRL1_MODE_SHIFT 16U
#define AES_CTRL1_MODE_MASK (0x7U << AES_CTRL1_MODE_SHIFT)

#define AES_KEY_SIZE_16 0U
#define AES_KEY_SIZE_32 1U
#define AES_KEY_SIZE_24 2U

#define AES_MIC_LEN_0 0U
#define AES_MIC_LEN_4 1U
#define AES_MIC_LEN_8 2U
#define AES_MIC_LEN_16 3U

#define AES_HW_MODE_ECB 0U
#define AES_HW_MODE_CBC 1U
#define AES_HW_MODE_CTR 2U
#define AES_HW_MODE_CCM 5U

/* CTRL2 fields */
#define AES_CTRL2_RESET BIT(0)

/* STATUS fields */
#define AES_STATUS_IF_FULL BIT(4)
#define AES_STATUS_OF_EMPTY BIT(7)
#define AES_STATUS_ERR_MASK (0x7U << 11U)
#define AES_STATUS_ERR_MIC (0x4U << 11U)

#define AES_BLOCK_SIZE 16U
#define AES_MAX_SESSIONS 4U

struct aes_in_seg {
    const uint8_t* data;
    size_t len;
};

struct aes_out_seg {
    uint8_t* data;
    size_t len;
};

struct crypto_mw320_session {
    uint8_t key[32];
    uint16_t key_len;
    enum cipher_mode mode;
    enum cipher_op op;
    uint16_t tag_len;
    uint16_t nonce_len;
    bool in_use;
};

struct crypto_mw320_config {
    uintptr_t base;
};

struct crypto_mw320_data {
    struct k_mutex lock;
    struct crypto_mw320_session sessions[AES_MAX_SESSIONS];
};

static void aes_hw_reset(uintptr_t base) {
    sys_write32(sys_read32(base + AES_CTRL2_OFF) | AES_CTRL2_RESET,
                base + AES_CTRL2_OFF);
    for (volatile uint32_t i = 0U; i < 32U; i++) {
        __asm__ volatile("nop");
    }
    sys_write32(sys_read32(base + AES_CTRL2_OFF) & ~AES_CTRL2_RESET,
                base + AES_CTRL2_OFF);
}

static void aes_hw_set_key(uintptr_t base, const uint8_t* key,
                           uint16_t key_len) {
    uint32_t ks = (key_len == 16U)   ? AES_KEY_SIZE_16
                  : (key_len == 24U) ? AES_KEY_SIZE_24
                                     : AES_KEY_SIZE_32;

    uint32_t ctrl1 = sys_read32(base + AES_CTRL1_OFF);
    ctrl1 =
        (ctrl1 & ~AES_CTRL1_KEY_SIZE_MASK) | (ks << AES_CTRL1_KEY_SIZE_SHIFT);
    sys_write32(ctrl1, base + AES_CTRL1_OFF);

    uint32_t words[8] = {0};
    memcpy(words, key, key_len);
    size_t nwords = key_len / 4U;
    for (size_t i = 0U; i < 8U; i++) {
        uint32_t val = (i < nwords) ? words[i] : 0U;
        sys_write32(val, base + AES_KEY0_OFF + ((7U - i) * 4U));
    }
}

static void aes_hw_set_iv_ccm(uintptr_t base,
                              const uint8_t iv[AES_BLOCK_SIZE]) {
    uint32_t words[4];
    memcpy(words, iv, sizeof(words));
    for (size_t i = 0U; i < 4U; i++) {
        sys_write32(words[i], base + AES_IV0_OFF + (i * 4U));
    }
}

static void aes_hw_set_iv_blk(uintptr_t base,
                              const uint8_t iv[AES_BLOCK_SIZE]) {
    uint32_t words[4];
    memcpy(words, iv, sizeof(words));
    for (size_t i = 0U; i < 4U; i++) {
        sys_write32(words[i], base + AES_IV0_OFF + ((3U - i) * 4U));
    }
}

static uint32_t aes_read_seg_word(struct aes_in_seg* segs, size_t nsegs,
                                  size_t* cur) {
    uint8_t bytes[4] = {0, 0, 0, 0};
    size_t filled = 0U;

    while (*cur < nsegs && filled < 4U) {
        struct aes_in_seg* s = &segs[*cur];
        if (s->len == 0U) {
            (*cur)++;
            continue;
        }
        size_t take = MIN(4U - filled, s->len);
        memcpy(&bytes[filled], s->data, take);
        s->data += take;
        s->len -= take;
        filled += take;
        if (s->len == 0U) {
            (*cur)++;
        }
    }

    uint32_t word;
    memcpy(&word, bytes, sizeof(word));
    return word;
}

static void aes_write_seg_word(struct aes_out_seg* segs, size_t nsegs,
                               size_t* cur, uint32_t word) {
    uint8_t bytes[4];
    memcpy(bytes, &word, sizeof(bytes));
    size_t consumed = 0U;

    while (*cur < nsegs && consumed < 4U) {
        struct aes_out_seg* s = &segs[*cur];
        if (s->len == 0U) {
            (*cur)++;
            continue;
        }
        size_t take = MIN(4U - consumed, s->len);
        if (s->data != NULL) {
            memcpy(s->data, &bytes[consumed], take);
            s->data += take;
        }
        s->len -= take;
        consumed += take;
        if (s->len == 0U) {
            (*cur)++;
        }
    }
}

static void aes_hw_run_blocks(uintptr_t base, const uint8_t* key,
                              uint16_t key_len, uint32_t hw_mode, bool decrypt,
                              const uint8_t* iv, const uint8_t* in,
                              uint8_t* out, size_t len) {
    aes_hw_reset(base);
    aes_hw_set_key(base, key, key_len);

    uint32_t ctrl1 = sys_read32(base + AES_CTRL1_OFF);
    ctrl1 &= ~(AES_CTRL1_MODE_MASK | AES_CTRL1_DECRYPT | AES_CTRL1_OUT_MIC);
    ctrl1 |= (hw_mode << AES_CTRL1_MODE_SHIFT) | AES_CTRL1_OUT_MSG;
    if (decrypt) {
        ctrl1 |= AES_CTRL1_DECRYPT;
    }
    sys_write32(ctrl1, base + AES_CTRL1_OFF);
    sys_write32((uint32_t)len, base + AES_MSTR_LEN_OFF);

    if (iv != NULL) {
        aes_hw_set_iv_blk(base, iv);
    }

    sys_write32(ctrl1 | AES_CTRL1_START, base + AES_CTRL1_OFF);

    size_t in_rem = len;
    size_t out_rem = len;

    while (out_rem > 0U) {
        uint32_t status = sys_read32(base + AES_STATUS_OFF);
        if (in_rem > 0U && (status & AES_STATUS_IF_FULL) == 0U) {
            uint32_t w;
            memcpy(&w, in, sizeof(w));
            sys_write32(w, base + AES_STR_IN_OFF);
            in += sizeof(w);
            in_rem -= sizeof(w);
        }
        if ((sys_read32(base + AES_STATUS_OFF) & AES_STATUS_OF_EMPTY) == 0U) {
            uint32_t w = sys_read32(base + AES_STR_OUT_OFF);
            memcpy(out, &w, sizeof(w));
            out += sizeof(w);
            out_rem -= sizeof(w);
        }
    }

    sys_write32(sys_read32(base + AES_CTRL1_OFF) & ~AES_CTRL1_START,
                base + AES_CTRL1_OFF);
}

static int crypto_mw320_ecb_op(struct cipher_ctx* ctx, struct cipher_pkt* pkt) {
    const struct device* dev = ctx->device;
    const struct crypto_mw320_config* cfg = dev->config;
    struct crypto_mw320_data* data = dev->data;
    struct crypto_mw320_session* sess = ctx->drv_sessn_state;

    if ((pkt->in_len % AES_BLOCK_SIZE) != 0U ||
        pkt->out_buf_max < pkt->in_len) {
        return -EINVAL;
    }

    if (pkt->in_len == 0U) {
        pkt->out_len = 0U;
        return 0;
    }

    k_mutex_lock(&data->lock, K_FOREVER);
    aes_hw_run_blocks(cfg->base, sess->key, sess->key_len, AES_HW_MODE_ECB,
                      sess->op == CRYPTO_CIPHER_OP_DECRYPT, NULL, pkt->in_buf,
                      pkt->out_buf, pkt->in_len);
    k_mutex_unlock(&data->lock);

    pkt->out_len = pkt->in_len;
    return 0;
}

static int crypto_mw320_cbc_op(struct cipher_ctx* ctx, struct cipher_pkt* pkt,
                               uint8_t* iv) {
    const struct device* dev = ctx->device;
    const struct crypto_mw320_config* cfg = dev->config;
    struct crypto_mw320_data* data = dev->data;
    struct crypto_mw320_session* sess = ctx->drv_sessn_state;

    if (iv == NULL || (pkt->in_len % AES_BLOCK_SIZE) != 0U) {
        return -EINVAL;
    }

    bool no_prefix = (ctx->flags & CAP_NO_IV_PREFIX) != 0U;
    uint8_t* out = pkt->out_buf;
    size_t out_offset = 0U;

    if (!no_prefix && sess->op == CRYPTO_CIPHER_OP_ENCRYPT) {
        if (pkt->out_buf_max < pkt->in_len + AES_BLOCK_SIZE) {
            return -EINVAL;
        }
        memcpy(out, iv, AES_BLOCK_SIZE);
        out += AES_BLOCK_SIZE;
        out_offset = AES_BLOCK_SIZE;
    } else if (pkt->out_buf_max < pkt->in_len) {
        return -EINVAL;
    }

    if (pkt->in_len > 0U) {
        k_mutex_lock(&data->lock, K_FOREVER);
        aes_hw_run_blocks(cfg->base, sess->key, sess->key_len, AES_HW_MODE_CBC,
                          sess->op == CRYPTO_CIPHER_OP_DECRYPT, iv, pkt->in_buf,
                          out, pkt->in_len);
        k_mutex_unlock(&data->lock);
    }

    pkt->out_len = pkt->in_len + out_offset;
    return 0;
}

static int crypto_mw320_ctr_op(struct cipher_ctx* ctx, struct cipher_pkt* pkt,
                               uint8_t* iv) {
    const struct device* dev = ctx->device;
    const struct crypto_mw320_config* cfg = dev->config;
    struct crypto_mw320_data* data = dev->data;
    struct crypto_mw320_session* sess = ctx->drv_sessn_state;

    if (iv == NULL || pkt->out_buf_max < pkt->in_len) {
        return -EINVAL;
    }

    if (pkt->in_len == 0U) {
        pkt->out_len = 0U;
        return 0;
    }

    uint8_t ctr_iv[AES_BLOCK_SIZE] = {0};
    uint32_t ctr_len_bytes = ctx->mode_params.ctr_info.ctr_len >> 3U;
    size_t iv_copy = (ctr_len_bytes < AES_BLOCK_SIZE)
                         ? (AES_BLOCK_SIZE - ctr_len_bytes)
                         : AES_BLOCK_SIZE;
    memcpy(ctr_iv, iv, iv_copy);

    size_t full_blocks = pkt->in_len & ~(AES_BLOCK_SIZE - 1U);
    size_t tail = pkt->in_len - full_blocks;

    k_mutex_lock(&data->lock, K_FOREVER);

    if (full_blocks > 0U) {
        aes_hw_run_blocks(cfg->base, sess->key, sess->key_len, AES_HW_MODE_CTR,
                          false, ctr_iv, pkt->in_buf, pkt->out_buf,
                          full_blocks);
        /* Advance 128-bit big-endian counter by number of full blocks */
        uint32_t carry = (uint32_t)(full_blocks / AES_BLOCK_SIZE);
        for (int i = AES_BLOCK_SIZE - 1; i >= 0 && carry > 0U; i--) {
            uint32_t sum = (uint32_t)ctr_iv[i] + (carry & 0xFFU);
            ctr_iv[i] = (uint8_t)(sum & 0xFFU);
            carry = (carry >> 8U) + (sum >> 8U);
        }
    }

    if (tail > 0U) {
        uint8_t pad_in[AES_BLOCK_SIZE] = {0};
        uint8_t pad_out[AES_BLOCK_SIZE] = {0};
        memcpy(pad_in, pkt->in_buf + full_blocks, tail);
        aes_hw_run_blocks(cfg->base, sess->key, sess->key_len, AES_HW_MODE_CTR,
                          false, ctr_iv, pad_in, pad_out, AES_BLOCK_SIZE);
        memcpy(pkt->out_buf + full_blocks, pad_out, tail);
    }

    k_mutex_unlock(&data->lock);

    pkt->out_len = pkt->in_len;
    return 0;
}

static int crypto_mw320_ccm_op(struct cipher_ctx* ctx,
                               struct cipher_aead_pkt* aead_pkt,
                               uint8_t* nonce) {
    const struct device* dev = ctx->device;
    const struct crypto_mw320_config* cfg = dev->config;
    struct crypto_mw320_data* data = dev->data;
    struct crypto_mw320_session* sess = ctx->drv_sessn_state;
    struct cipher_pkt* pkt = aead_pkt->pkt;

    if (nonce == NULL || pkt == NULL || sess->nonce_len < 7U ||
        sess->nonce_len > 13U) {
        return -EINVAL;
    }

    uint32_t mic_code;
    switch (sess->tag_len) {
        case 0U:
            mic_code = AES_MIC_LEN_0;
            break;
        case 4U:
            mic_code = AES_MIC_LEN_4;
            break;
        case 8U:
            mic_code = AES_MIC_LEN_8;
            break;
        case 16U:
            mic_code = AES_MIC_LEN_16;
            break;
        default:
            return -ENOTSUP;
    }

    bool decrypt = (sess->op == CRYPTO_CIPHER_OP_DECRYPT);
    size_t msg_len = pkt->in_len;
    size_t ad_len = aead_pkt->ad_len;
    size_t tag_len = sess->tag_len;

    if (pkt->out_buf_max < msg_len) {
        return -EINVAL;
    }

    uint8_t local_iv[AES_BLOCK_SIZE] = {0};
    memcpy(local_iv, nonce, sess->nonce_len);
    local_iv[13] = (uint8_t)(15U - sess->nonce_len);

    k_mutex_lock(&data->lock, K_FOREVER);

    aes_hw_reset(cfg->base);
    aes_hw_set_key(cfg->base, sess->key, sess->key_len);
    aes_hw_set_iv_ccm(cfg->base, local_iv);

    uint32_t ctrl1 = sys_read32(cfg->base + AES_CTRL1_OFF);
    ctrl1 &= ~(AES_CTRL1_MODE_MASK | AES_CTRL1_DECRYPT |
               AES_CTRL1_MIC_LEN_MASK | AES_CTRL1_OUT_MIC);
    ctrl1 |= (AES_HW_MODE_CCM << AES_CTRL1_MODE_SHIFT) |
             (mic_code << AES_CTRL1_MIC_LEN_SHIFT) | AES_CTRL1_OUT_MSG;
    if (decrypt) {
        ctrl1 |= AES_CTRL1_DECRYPT;
    } else if (tag_len > 0U) {
        ctrl1 |= AES_CTRL1_OUT_MIC;
    }

    sys_write32(ctrl1, cfg->base + AES_CTRL1_OFF);
    sys_write32((uint32_t)ad_len, cfg->base + AES_ASTR_LEN_OFF);
    sys_write32((uint32_t)msg_len, cfg->base + AES_MSTR_LEN_OFF);

    struct aes_in_seg in_segs[3];
    size_t n_in = 0U;
    int32_t in_rem = 0;

    struct aes_out_seg out_segs[3];
    size_t n_out = 0U;
    int32_t out_rem = 0;

    if (!decrypt) {
        in_segs[0] = (struct aes_in_seg){aead_pkt->ad, ad_len};
        in_segs[1] = (struct aes_in_seg){pkt->in_buf, msg_len};
        n_in = 2U;
        in_rem = (int32_t)(ad_len + msg_len);

        out_segs[0] = (struct aes_out_seg){NULL, ad_len};
        out_segs[1] = (struct aes_out_seg){pkt->out_buf, msg_len};
        out_segs[2] = (struct aes_out_seg){aead_pkt->tag, tag_len};
        n_out = 3U;
        out_rem = (int32_t)(ad_len + msg_len + tag_len);
    } else {
        in_segs[0] = (struct aes_in_seg){aead_pkt->ad, ad_len};
        in_segs[1] = (struct aes_in_seg){pkt->in_buf, msg_len};
        in_segs[2] = (struct aes_in_seg){aead_pkt->tag, tag_len};
        n_in = 3U;
        in_rem = (int32_t)(ad_len + msg_len + tag_len);

        out_segs[0] = (struct aes_out_seg){NULL, ad_len};
        out_segs[1] = (struct aes_out_seg){pkt->out_buf, msg_len};
        n_out = 2U;
        out_rem = (int32_t)(ad_len + msg_len);
    }

    sys_write32(ctrl1 | AES_CTRL1_START, cfg->base + AES_CTRL1_OFF);

    size_t cur_in = 0U;
    size_t cur_out = 0U;
    uint32_t next_word = aes_read_seg_word(in_segs, n_in, &cur_in);
    int rc = 0;

    while (out_rem > 0) {
        uint32_t status = sys_read32(cfg->base + AES_STATUS_OFF);
        if (decrypt && (status & AES_STATUS_ERR_MASK) == AES_STATUS_ERR_MIC) {
            rc = -EIO;
            break;
        }
        if (in_rem > 0 && (status & AES_STATUS_IF_FULL) == 0U) {
            sys_write32(next_word, cfg->base + AES_STR_IN_OFF);
            in_rem -= 4;
            if (in_rem > 0) {
                next_word = aes_read_seg_word(in_segs, n_in, &cur_in);
            }
        }
        if ((sys_read32(cfg->base + AES_STATUS_OFF) & AES_STATUS_OF_EMPTY) ==
            0U) {
            uint32_t ow = sys_read32(cfg->base + AES_STR_OUT_OFF);
            aes_write_seg_word(out_segs, n_out, &cur_out, ow);
            out_rem -= 4;
        }
    }

    if (rc == 0 && decrypt && tag_len > 0U) {
        /* Ensure remaining tag bytes are fed and hardware finishes check */
        while (in_rem > 0) {
            if ((sys_read32(cfg->base + AES_STATUS_OFF) & AES_STATUS_IF_FULL) ==
                0U) {
                sys_write32(next_word, cfg->base + AES_STR_IN_OFF);
                in_rem -= 4;
                if (in_rem > 0) {
                    next_word = aes_read_seg_word(in_segs, n_in, &cur_in);
                }
            }
        }
        while ((sys_read32(cfg->base + AES_STATUS_OFF) & BIT(0)) == 0U) {
            if ((sys_read32(cfg->base + AES_STATUS_OFF) &
                 AES_STATUS_ERR_MASK) == AES_STATUS_ERR_MIC) {
                rc = -EIO;
                break;
            }
        }
        if ((sys_read32(cfg->base + AES_STATUS_OFF) & AES_STATUS_ERR_MASK) ==
            AES_STATUS_ERR_MIC) {
            rc = -EIO;
        }
    }

    sys_write32(sys_read32(cfg->base + AES_CTRL1_OFF) & ~AES_CTRL1_START,
                cfg->base + AES_CTRL1_OFF);

    k_mutex_unlock(&data->lock);

    if (rc != 0) {
        if (decrypt && pkt->out_buf != NULL && msg_len > 0U) {
            memset(pkt->out_buf, 0, msg_len);
        }
        pkt->out_len = 0U;
        return rc;
    }

    pkt->out_len = msg_len;
    return 0;
}

static int crypto_mw320_query_caps(const struct device* dev) {
    ARG_UNUSED(dev);
    return CAP_RAW_KEY | CAP_SYNC_OPS | CAP_SEPARATE_IO_BUFS | CAP_INPLACE_OPS |
           CAP_NO_IV_PREFIX;
}

static int crypto_mw320_begin_session(const struct device* dev,
                                      struct cipher_ctx* ctx,
                                      enum cipher_algo algo,
                                      enum cipher_mode mode,
                                      enum cipher_op op_type) {
    struct crypto_mw320_data* data = dev->data;

    if (algo != CRYPTO_CIPHER_ALGO_AES) {
        return -ENOTSUP;
    }

    if (ctx->keylen != 16U && ctx->keylen != 24U && ctx->keylen != 32U) {
        return -EINVAL;
    }

    if (ctx->key.bit_stream == NULL) {
        return -EINVAL;
    }

    if (mode != CRYPTO_CIPHER_MODE_ECB && mode != CRYPTO_CIPHER_MODE_CBC &&
        mode != CRYPTO_CIPHER_MODE_CTR && mode != CRYPTO_CIPHER_MODE_CCM) {
        return -ENOTSUP;
    }

    if (mode == CRYPTO_CIPHER_MODE_CCM) {
        uint16_t tl = ctx->mode_params.ccm_info.tag_len;
        uint16_t nl = ctx->mode_params.ccm_info.nonce_len;
        if ((tl != 0U && tl != 4U && tl != 8U && tl != 16U) || nl < 7U ||
            nl > 13U) {
            return -ENOTSUP;
        }
    }

    k_mutex_lock(&data->lock, K_FOREVER);

    struct crypto_mw320_session* sess = NULL;
    for (size_t i = 0U; i < AES_MAX_SESSIONS; i++) {
        if (!data->sessions[i].in_use) {
            sess = &data->sessions[i];
            sess->in_use = true;
            break;
        }
    }

    k_mutex_unlock(&data->lock);

    if (sess == NULL) {
        return -ENOMEM;
    }

    memcpy(sess->key, ctx->key.bit_stream, ctx->keylen);
    sess->key_len = ctx->keylen;
    sess->mode = mode;
    sess->op = op_type;
    if (mode == CRYPTO_CIPHER_MODE_CCM) {
        sess->tag_len = ctx->mode_params.ccm_info.tag_len;
        sess->nonce_len = ctx->mode_params.ccm_info.nonce_len;
    }

    ctx->drv_sessn_state = sess;
    ctx->device = dev;

    switch (mode) {
        case CRYPTO_CIPHER_MODE_ECB:
            ctx->ops.block_crypt_hndlr = crypto_mw320_ecb_op;
            break;
        case CRYPTO_CIPHER_MODE_CBC:
            ctx->ops.cbc_crypt_hndlr = crypto_mw320_cbc_op;
            break;
        case CRYPTO_CIPHER_MODE_CTR:
            ctx->ops.ctr_crypt_hndlr = crypto_mw320_ctr_op;
            break;
        case CRYPTO_CIPHER_MODE_CCM:
            ctx->ops.ccm_crypt_hndlr = crypto_mw320_ccm_op;
            break;
        default:
            break;
    }

    return 0;
}

static int crypto_mw320_free_session(const struct device* dev,
                                     struct cipher_ctx* ctx) {
    struct crypto_mw320_data* data = dev->data;
    struct crypto_mw320_session* sess = ctx->drv_sessn_state;

    if (sess == NULL) {
        return 0;
    }

    k_mutex_lock(&data->lock, K_FOREVER);
    memset(sess, 0, sizeof(*sess));
    k_mutex_unlock(&data->lock);

    ctx->drv_sessn_state = NULL;
    return 0;
}

static int crypto_mw320_pm_action(const struct device* dev,
                                  enum pm_device_action action) {
    const struct crypto_mw320_config* cfg = dev->config;

    switch (action) {
        case PM_DEVICE_ACTION_TURN_ON:
            aes_hw_reset(cfg->base);
            sys_write32(AES_CTRL1_OUT_MSG | AES_CTRL1_OUT_MIC,
                        cfg->base + AES_CTRL1_OFF);
            sys_write32(0x7U, cfg->base + AES_IMR_OFF);
            sys_write32(sys_read32(cfg->base + AES_IRSR_OFF),
                        cfg->base + AES_ICR_OFF);
            return 0;
        case PM_DEVICE_ACTION_RESUME:
        case PM_DEVICE_ACTION_SUSPEND:
        case PM_DEVICE_ACTION_TURN_OFF:
            return 0;
        default:
            return -ENOTSUP;
    }
}

static int crypto_mw320_init(const struct device* dev) {
    struct crypto_mw320_data* data = dev->data;

    k_mutex_init(&data->lock);
    return pm_device_driver_init(dev, crypto_mw320_pm_action);
}

static DEVICE_API(crypto, crypto_mw320_api) = {
    .query_hw_caps = crypto_mw320_query_caps,
    .cipher_begin_session = crypto_mw320_begin_session,
    .cipher_free_session = crypto_mw320_free_session,
};

static const struct crypto_mw320_config crypto_mw320_cfg = {
    .base = DT_INST_REG_ADDR(0),
};

static struct crypto_mw320_data crypto_mw320_drv_data;

PM_DEVICE_DT_INST_DEFINE(0, crypto_mw320_pm_action);

DEVICE_DT_INST_DEFINE(0, crypto_mw320_init, PM_DEVICE_DT_INST_GET(0),
                      &crypto_mw320_drv_data, &crypto_mw320_cfg, POST_KERNEL,
                      CONFIG_CRYPTO_INIT_PRIORITY, &crypto_mw320_api);
