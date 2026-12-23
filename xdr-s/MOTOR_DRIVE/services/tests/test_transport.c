// Host-only protocol loopback. No physical bus or USB device.
#include "bus_com.h"
#include "can_id.h"
#include "../control_link.h"
#include "uart_com.h"
#include "crc.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

uint32_t bsp_critical_enter(void) { return 0; }
void bsp_critical_exit(uint32_t token) { assert(!token); }

static bool online;
static bool poll_bus(void *dev, tBusStats *stats) {
    (void)dev; (void)stats;
    return online;
}

static void can_queue(void) {
    tBusDriver bus={0};
    tBus_Frame frame;
    tBus_Frame target={.id=0x61,.data_len=8};
    tBus_Frame stop={.id=0x21};
    assert(!bus_push(&bus,&(tBus_Frame){.data_len=9},BUS_FIFO));
    for(unsigned i=0;i<1000;i++) {
        target.received_ms=i;
        assert(bus_push(&bus,&target,BUS_LATEST));
    }
    assert(bus_process_frame(&bus,&frame) && frame.received_ms==999);
    assert(!bus_process_frame(&bus,&frame));
    for(unsigned i=0;i<BUS_RX_SLOTS;i++) assert(bus_push(&bus,&target,BUS_FIFO));
    assert(!bus_push(&bus,&target,BUS_FIFO));
    assert(bus_push(&bus,&stop,BUS_RELEASE));
    assert(!bus_push(&bus,&target,BUS_LATEST));
    assert(bus_process_frame(&bus,&frame) && frame.id==0x21 && frame.data_len==0);
    assert(!bus_process_frame(&bus,&frame));
    assert(bus.stats.rx_full==1);
    static const tBusOps ops={.poll=poll_bus};
    bus.handle=&(tBusDevHandle){.ops=&ops};
    bus.dstate=DEV_ONLINE;
    assert(bus_push(&bus,&target,BUS_FIFO));
    bus_poll(&bus);
    bus_poll(&bus);
    assert(bus.recovering && bus.stats.bus_off==1 && !bus.count);
    assert(!bus_push(&bus,&target,BUS_FIFO));
    assert(!bus_send(&bus,&target) && bus.stats.tx_drop==1);
    online=true;
    bus_poll(&bus);
    assert(!bus.recovering && !bus_process_frame(&bus,&frame));
    assert(bus_push(&bus,&stop,BUS_RELEASE));
    online=false;
    bus_poll(&bus);
    assert(bus.stats.bus_off==2 && bus_process_frame(&bus,&frame) && frame.id==stop.id);
    online=true;
    bus_poll(&bus);
    assert(!can_command(0) && !can_code(CMD_PARAM_SAVE));
    assert(can_code(CMD_DISABLE)==1 && can_code(CMD_CTRL_CONFIG)==2);
    assert(can_command(3)==CMD_MIT_CTRL);
    for(unsigned code=1;code<=63;code++)
        if(can_command(code)) assert(can_code(can_command(code))==code);
    for(unsigned pass=0;pass<1000;pass++) {
        for(int i=0;i<17;i++) {
            target.id=123; target.data[0]=i;
            assert(bus_push(&bus,&target,BUS_FIFO)==(i<16));
        }
        for(int i=0;i<16;i++) {
            assert(bus_process_frame(&bus,&frame));
            assert(frame.id==123 && frame.data_len==8 && frame.data[0]==i);
        }
        assert(!bus_process_frame(&bus,&frame));
    }
}

static void uart_frames(void) {
    tUartDriver port={0};
    uint8_t rx[256],buf[UART_MAX_PKT_SIZE+4],tx[UART_MAX_PKT_SIZE+5];
    const tUartOps ops={0};
    tUartDevHandle handle={&ops,&port};
    tUartBuffer buffers={rx,sizeof rx,buf,tx};
    assert(uart_init(&port,&handle,&buffers));
    tUart_Frame out;
    unsigned crc_tails=0;
    for(unsigned n=0;n<=UART_MAX_PKT_SIZE;n++) {
        for(unsigned id=0;id<=255;id++) {
            tx[0]=port.pkt_head;
            tx[1]=id;
            tx[2]=n;
            for(unsigned i=0;i<n;i++) tx[i+3]=i%2?port.pkt_tail:port.pkt_head;
            tx[n+3]=crc8(tx+1,n+2);
            crc_tails+=tx[n+3]==port.pkt_tail;
            tx[n+4]=port.pkt_tail;
            unsigned split=1+id%(n+4);
            assert(!queue_static_enqueue_bulk(&port.rx_queue,tx,split));
            assert(!uart_process_frame(&port,&out));
            assert(!queue_static_enqueue_bulk(&port.rx_queue,tx+split,n+5-split));
            assert(uart_process_frame(&port,&out));
            assert(out.id==id && out.data_len==n && !memcmp(tx+3,out.data,n));
        }
    }
    assert(crc_tails==129);
    uint8_t invalid[]={port.pkt_head,2,255};
    assert(!queue_static_enqueue_bulk(&port.rx_queue,invalid,sizeof invalid));
    assert(!queue_static_enqueue_bulk(&port.rx_queue,tx,sizeof tx));
    assert(uart_process_frame(&port,&out) && out.data_len==128);
    tx[4]^=1;
    assert(!queue_static_enqueue_bulk(&port.rx_queue,tx,sizeof tx));
    assert(!uart_process_frame(&port,&out));
}

#ifdef _WIN32
#include <windows.h>
static tStaticQueue fifo;
enum { WORDS = 250000 };
static DWORD WINAPI produce(void *unused) {
    (void)unused;
    for(uint32_t i=0;i<WORDS;i++)
        while(queue_static_enqueue_bulk(&fifo,(const uint8_t *)&i,sizeof i)!=QUEUE_STATUS_OK)
            SwitchToThread();
    return 0;
}

static void concurrent_queue(void) {
    uint8_t storage[256];
    assert(!queue_static_init(&fifo,storage,sizeof storage));
    HANDLE worker=CreateThread(NULL,0,produce,NULL,0,NULL);
    assert(worker);
    for(uint32_t i=0;i<WORDS;i++) {
        uint32_t actual;
        while(queue_static_dequeue_bulk(&fifo,(uint8_t *)&actual,sizeof actual)!=QUEUE_STATUS_OK)
            SwitchToThread();
        assert(actual==i);
    }
    assert(WaitForSingleObject(worker,5000)==WAIT_OBJECT_0);
    CloseHandle(worker);
    assert(queue_is_empty(&fifo));
    puts("SPSC 250000 ordered transfers passed");
}
#endif

static void test_control_link(void) {
    const uint32_t start = UINT32_MAX - 99U;
    for (unsigned owner = PORT_UART; owner <= PORT_CAN; ++owner) {
        tControlLink link = {.active = true, .port = owner, .last_ms = start};
        for (unsigned other = PORT_UART; other <= PORT_CAN; ++other) {
            assert(control_owns(&link, other) == (owner == other));
            if (other != owner) control_heartbeat(&link, other, start + 100U);
        }
        assert(link.last_ms == start);
        control_heartbeat(&link, owner, start + 200U);
        uint32_t deadline = start + (owner == PORT_CAN ? 250U : 1200U);
        assert(!control_expired(&link, false, deadline - 1U));
        assert(control_expired(&link, false, deadline));
        assert(!control_expired(&link, false, deadline + 1U));
        control_heartbeat(&link, owner, deadline + 2U);
        assert(!control_owns(&link, owner));
        link.active = true;
        assert(!control_expired(&link, true, deadline));
        assert(!control_owns(&link, owner));
    }
    puts("Control ownership, heartbeat, idle and wraparound deadlines passed");
}

int main(void) {
    test_control_link();
#ifdef _WIN32
    concurrent_queue();
#endif
    can_queue();
    uart_frames();
    puts("CAN 16000 packets, UART 33024 frames passed");
}

