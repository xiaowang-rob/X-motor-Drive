#include "bsp_flash.h"
#include "parameters.h"
#include "crc.h"
#include <stddef.h>

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint8_t flash[3*4096];
static uint32_t write_limit=UINT32_MAX, erase_limit=UINT32_MAX, last_addr, last_len;
static bool corrupt_write;
static bool fail_read;
static bool fail_write;
static bool legacy_padding;
static unsigned interrupted_erases;

static bool open_dev(void *dev, uint32_t *size) {
    *size = sizeof(flash);
    return dev != NULL;
}

static bool read_dev(void *dev, uint32_t addr, uint8_t *data, uint32_t len) {
    if (fail_read) return false;
    assert(addr <= sizeof(flash) && len <= sizeof(flash) - addr);
    memcpy(data, (uint8_t *)dev + addr, len);
    return true;
}

static bool write_dev(void *dev, uint32_t addr, const uint8_t *data, uint32_t len) {
    uint8_t *bytes = dev;
    assert((addr & 7U) == 0);
    assert(addr <= sizeof(flash) && len <= sizeof(flash) - addr);
    if (fail_write)
        return false;
    last_addr=addr;
    last_len=len;
    for (uint32_t i = 0; i < len; ++i) {
        if (i==write_limit) return false;
        assert(bytes[addr + i] == 0xFFU);
        bytes[addr + i] = data[i];
    }
    if (corrupt_write) bytes[addr+len-1]^=1;
    if (legacy_padding) {
        uint32_t padding = (8U - (len & 7U)) & 7U;
        assert(padding <= sizeof(flash) - addr - len);
        memset(bytes + addr + len, 0xEE, padding);
    }
    return true;
}

static bool erase_dev(void *dev, uint32_t addr, uint32_t len) {
    assert(!(addr%4096) && !(len%4096) && addr+len<=sizeof flash);
    memset((uint8_t *)dev+addr, 0xFF, len<erase_limit ? len : erase_limit);
    if (len > erase_limit) ++interrupted_erases;
    return len<=erase_limit;
}

const tStorageDevHandle *Get_ParamPartHandle(void) {
    static const tStorageOps ops = {
        .open = open_dev, .read = read_dev, .write = write_dev, .erase_addr = erase_dev,
    };
    static const tStorageDevHandle handle = {.ops = &ops, .dev = flash};
    return &handle;
}

static void test_storage(void) {
    tStorage storage;
    const uint8_t data[13] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13};
    uint8_t out[sizeof(data)];

    memset(flash, 0xFF, sizeof(flash));
    assert(storage_init(&storage, Get_ParamPartHandle()));
    assert(!storage_read(&storage, out, sizeof(out)));
    assert(storage_append(&storage, data, sizeof(data)));
    assert(storage_init(&storage, Get_ParamPartHandle()));
    assert(storage_read(&storage, out, sizeof(out)));
    assert(memcmp(data, out, sizeof(out)) == 0);
    assert(storage_erase(&storage));
    assert(!storage_read(&storage, out, sizeof(out)));
}

static void test_legacy_current_gains(bool s5) {
    tParamService param;
    memset(flash, 0xFF, sizeof(flash));
    assert(param_init(&param));
    tParameter old = param.value;
    old.dclkp = old.qclkp = 0.31f;
    old.dclki = old.qclki = 4;
    old.dclbw = old.qclbw = 500;
    old.fw_current_ratio = 0.75f;
    old.can_id = 712;
    old.current_feedforward = CURRENT_FF_L;
    uint8_t record[sizeof(tParameter)+8] = {0};
    size_t prefix = offsetof(tParameter, can_rate);
    size_t size = s5 ? offsetof(tParameter, motor_max_current) : offsetof(tParameter, current_feedforward);
    float margin = 0.25f;
    memcpy(record,&old,prefix);
    memcpy(record+prefix,&margin,sizeof(margin));
    memcpy(record+prefix+8,(const uint8_t *)&old+prefix,size-prefix);
    struct { uint32_t reserved[2]; uint16_t size; uint32_t crc; } hdr = {
        .size = size + 8
    };
    hdr.crc = crc32(record, hdr.size);
    memcpy(flash, &hdr, sizeof(hdr));
    memcpy(flash + sizeof(hdr), record, hdr.size);
    assert(param_init(&param) && param.legacy_current_pi == !s5);
    assert(param.value.can_id == 712 && param.value.motor_max_current == 3.75f);
    assert(param.value.dclkp == (s5 ? 0.31f : 0.0f) && param.value.qclki == (s5 ? 4.0f : 0.0f));
    assert(param.value.qclbw == 500 && param.value.fw_current_ratio == 0.75f);
    assert(param.value.current_feedforward == (s5 ? CURRENT_FF_L : CURRENT_FF_OFF));
    param.value.qclkp = 0.91f;
    assert(param_save(&param));
    assert(param_init(&param) && !param.legacy_current_pi);
    assert(param.value.qclkp == 0.91f);
}

static void test_parameters(void) {
    tParamService param;
    memset(flash, 0xFF, sizeof(flash));

    assert(param_init(&param));
    float default_duty = param.value.fw_duty_threshold;
    float saved_duty = default_duty * 0.5f;
    param.value.fw_duty_threshold = saved_duty;
    legacy_padding = true;
    assert(param_save(&param));
    legacy_padding = false;
    assert(param_init(&param));
    assert(param.value.fw_duty_threshold == saved_duty);

    param.value.fw_duty_threshold = default_duty;
    fail_write = true;
    assert(!param_save(&param));
    param.value.fw_duty_threshold = saved_duty;
    assert(!param_reset(&param));
    assert(param.value.fw_duty_threshold == saved_duty);
    fail_write = false;
    assert(param_init(&param));
    assert(param.value.fw_duty_threshold == saved_duty);

    assert(param_reset(&param));
    assert(param_init(&param));
    assert(param.value.fw_duty_threshold == default_duty);
}

static void test_parameter_rollover(void) {
    tParamService param;
    memset(flash, 0xFF, sizeof(flash));
    assert(param_init(&param));
    unsigned wraps = 0;
    for (unsigned i = 0; i < 160; ++i) {
        uint32_t before = param.storage.free_addr;
        param.value.can_id = 100 + i;
        assert(param_save(&param));
        if (param.storage.free_addr < before)
            ++wraps;
        assert(param_init(&param));
        assert(param.value.can_id == 100 + i);
    }
    assert(wraps >= 2);
}

static void test_torn_write(void) {
    tParamService p;
    memset(flash,0xff,sizeof flash);
    assert(param_init(&p));
    p.value.can_id=7;
    assert(param_save(&p));
    p.value.can_id=8;
    write_limit=32;
    assert(!param_save(&p));
    write_limit=UINT32_MAX;
    assert(param_init(&p) && p.value.can_id==7);
    assert(param_save(&p));
    assert(param_init(&p) && p.value.can_id==7);
}

static void test_page_rotation(void) {
    static uint8_t snapshot[sizeof flash];
    tParamService p;
    memset(flash,0xff,sizeof flash);
    assert(param_init(&p) && !p.recovery_required);
    p.value.can_id=7;
    assert(param_save(&p));
    unsigned stride=p.storage.free_addr;
    unsigned records=4096/stride;
    for(unsigned i=1;i<records*3;i++) assert(param_save(&p));
    memcpy(snapshot,flash,sizeof flash);
    unsigned len=last_len;
    for(unsigned cut=0;cut<4096;cut+=8) {
        memcpy(flash,snapshot,sizeof flash);
        assert(param_init(&p) && p.value.can_id==7);
        erase_limit=cut;
        assert(!param_reset(&p) && p.value.can_id==7);
        erase_limit=UINT32_MAX;
        assert(param_init(&p) && p.value.can_id==7 && !p.recovery_required);
    }
    for(unsigned cut=0;cut<len;cut++) {
        memcpy(flash,snapshot,sizeof flash);
        assert(param_init(&p));
        p.value.can_id=8;
        write_limit=cut;
        assert(!param_save(&p));
        write_limit=UINT32_MAX;
        assert(param_init(&p) && p.value.can_id==7 && !p.recovery_required);
        p.value.can_id=9;
        assert(param_save(&p) && param_init(&p) && p.value.can_id==9);
    }
    memcpy(flash,snapshot,sizeof flash);
    assert(param_init(&p));
    p.value.can_id=8;
    corrupt_write=true;
    assert(!param_save(&p));
    corrupt_write=false;
    assert(param_init(&p) && p.value.can_id==7);
    p.value.can_id=8;
    assert(param_save(&p) && last_addr==0);
    for(unsigned bit=0;bit<len*8;bit++) {
        if(bit/8==10 || bit/8==11) continue; // header alignment padding
        flash[bit/8]^=1U<<(bit%8);
        assert(param_init(&p) && p.value.can_id==7);
        flash[bit/8]^=1U<<(bit%8);
    }
    assert(param_init(&p) && p.value.can_id==8);
    printf("%u bytes, %u records/page, 512 erase cuts, %u write cuts, %u bit flips passed\n",
           len,records,len,len*8-16);
}

// Keep the same simulated flash across retries, page rotations and sequence wrap.
static void test_repeated_interruptions(void) {
    tParamService p;
    memset(flash, 0xff, sizeof flash);
    assert(param_init(&p));
    p.sequence = UINT32_MAX - 50;
    p.value.can_id = 1;
    assert(param_save(&p));
    interrupted_erases = 0;
    for (unsigned i = 1; i <= 180; ++i) {
        uint32_t seq = p.sequence;
        unsigned old = p.value.can_id;
        unsigned next = old % 15 + 1;
        // Alternate burst lengths so the successful retry cannot always
        // coincide with the same slot in a 15-record page.
        for (unsigned j = 0; j < 1U + 2U * (i % 2U); ++j) {
            // A partial append consumes a slot. Let the mock detect actual erases.
            erase_limit = ((i * 337U + j * 173U) % 512U) * 8U;
            p.value.can_id = next;
            write_limit = (i * 37U + j * 89U) % last_len;
            assert(!param_save(&p));
            erase_limit = UINT32_MAX;
            write_limit = UINT32_MAX;
            assert(param_init(&p) && !p.recovery_required);
            assert(p.sequence == seq && p.value.can_id == old);
        }
        p.value.can_id = next;
        assert(param_save(&p) && param_init(&p) && !p.recovery_required);
        assert(p.value.can_id == next && p.sequence == (seq == UINT32_MAX ? 1U : seq + 1U));
    }
    assert(interrupted_erases >= 3);
    printf("180 retries, %u interrupted writes, %u interrupted erases passed\n",
           360 - interrupted_erases, interrupted_erases);
}

static void test_recovery(void) {
    tParamService p;
    memset(flash,0xff,sizeof flash);
    flash[3]=0;
    assert(param_init(&p) && p.recovery_required);
    assert(param_reset(&p) && param_init(&p) && !p.recovery_required);
    fail_read=true;
    assert(param_init(&p) && p.recovery_required && !param_save(&p) && !param_reset(&p));
    fail_read=false;
    assert(param_init(&p) && !p.recovery_required);
    p.value.can_id=9;
    assert(param_save(&p));
    memset(flash+last_addr,0,8); // pre-journal S6
    memset(flash,0xff,last_addr);
    assert(param_init(&p) && !p.sequence && p.value.can_id==9);
    p.value.can_id=10;
    assert(param_save(&p) && param_init(&p) && p.value.can_id==10);
    p.value.motor_rs=NAN;
    assert(!param_save(&p));
    // Simulate a CRC-valid record produced by an older writer.
    uint8_t *body=flash+last_addr+16;
    memcpy(body+offsetof(tParameter,motor_rs),&p.value.motor_rs,sizeof(float));
    uint32_t crc=crc32(body,last_len-16);
    memcpy(body-4,&crc,4);
    assert(param_init(&p) && p.recovery_required && isfinite(p.value.motor_rs));
    assert(param_reset(&p) && param_init(&p) && !p.recovery_required);
}

static void test_legacy_page_boundary(void) {
    tParamService p;
    memset(flash,0xff,sizeof flash);
    assert(param_init(&p));
    p.value.can_id=6;
    assert(param_save(&p));
    unsigned len=last_len;
    unsigned at=sizeof flash-4096-128;
    memcpy(flash+at,flash,len);
    memset(flash+at,0,8); // S6, starting on page 1 and ending on page 2
    memset(flash,0xff,4096);
    memset(flash+at+len,0xee,4);
    assert(param_init(&p) && p.value.can_id==6 && !p.sequence);
    p.value.can_id=7;
    write_limit=24;
    assert(!param_save(&p));
    write_limit=UINT32_MAX;
    assert(param_init(&p) && p.value.can_id==6);
    p.sequence=UINT32_MAX-1;
    assert(param_save(&p) && param_init(&p) && p.sequence==UINT32_MAX);
    p.value.can_id=8;
    assert(param_save(&p) && param_init(&p) && p.sequence==1 && p.value.can_id==8);
}

static void test_field_offsets(void) {
    tParamService a={0}, b={0};
    uint8_t buf[4], n;
    eFieldValueType type;
    bool mapped[PARAM_NUM]={0};
#define CHECK_FIELD(id, name, kind, def) do {                                  \
    mapped[id]=true;                                                          \
    assert(param_field_type(id,&type) && type==kind);                         \
    n=field_value_type_size(type);                                            \
    assert(n==sizeof(a.value.name));                                          \
    memset(&a.value,0,sizeof a.value);                                        \
    memset(buf,1,sizeof buf);                                                 \
    param_set(&a,id,buf);                                                     \
    assert(!memcmp(&a.value.name,buf,n));                                     \
    memset(buf,0,sizeof buf);                                                 \
    param_get(&a,id,buf,&n);                                                  \
    assert(n==sizeof(a.value.name) && !memcmp(&a.value.name,buf,n));          \
    param_get(&b,id,buf,&n);                                                  \
    assert(!memcmp(buf,(uint8_t[4]){0},n));                                   \
} while(0);
    PARAM_FIELDS(CHECK_FIELD)
#undef CHECK_FIELD
    for(unsigned i=0;i<=255;i++){
        if(i<PARAM_NUM && mapped[i]) continue;
        assert(!param_field_type(i,&type));
        param_get(&a,i,buf,&n);
        assert(!n);
    }
}

static void test_weakening_storage(void) {
    tParamService p;
    memset(flash,0xff,sizeof flash);
    assert(param_init(&p) && !p.value.fw_enable);
    uint8_t invalid=2;
    param_set(&p,PARAM_FW_ENABLE,&invalid);
    assert(!p.value.fw_enable);
    p.value.fw_enable=true;
    assert(param_save(&p) && param_init(&p) && p.value.fw_enable);
    // Old images stored padding here. Even a nonzero byte must import as off.
    unsigned n=sizeof(tParameter);
    uint32_t legacy[] = {6,0x58445230U+6};
    memcpy(flash+16+n,legacy,sizeof legacy);
    flash[16+offsetof(tParameter,fw_enable)]=0xff;
    uint32_t crc=crc32(flash+16,n+sizeof legacy);
    memcpy(flash+12,&crc,sizeof crc);
    assert(param_init(&p) && !p.recovery_required && !p.value.fw_enable);
}

int main(void) {
    test_weakening_storage();
    test_field_offsets();
    test_torn_write();
    test_page_rotation();
    test_repeated_interruptions();
    test_recovery();
    test_legacy_page_boundary();
    test_parameter_rollover();
    test_storage();
    test_legacy_current_gains(false);
    test_legacy_current_gains(true);
    test_parameters();
    puts("storage tests passed");
}
