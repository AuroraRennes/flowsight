#include "bspconfig.h"
#include "xil_printf.h"
#include "xparameters.h"
#include "xil_io.h"
#include "xil_cache.h"

/* ---------------------------------------------------------------- */
/* ADDRESSES AND STRUCTS */

/* DDR-related */
#define DDR_BASE          0x40000000 // 1GB

/* DMA-related */
#define STM_DMA_REG_BASE   0x80010000 // AXI-Lite control registers
#define ETM0_DMA_REG_BASE  0x80020000

#define S2MM_SIZE     0x00000400   // DMA buffer size
#define CHUNK_SIZE    64           // DMA chunk per transfer

#define S2MM_CONTROL_REGISTER       0x30
#define S2MM_STATUS_REGISTER        0x34
#define S2MM_DST_ADDRESS_REGISTER   0x48
#define S2MM_BUFF_LENGTH_REGISTER   0x58

#define IOC_IRQ_FLAG    (1<<12)
#define IDLE_FLAG       (1<<1)
#define HALT_DMA        0x0
#define RUN_DMA         0x1
#define RESET_DMA       0x4
#define ENABLE_ALL_IRQ  0x7000

/* AXI-encoding-related */
#define ETM_SLOTS_PER_PACKET 4
#define ETM_SLOT_BYTES 12

#define STM_SLOT_BYTES 8
#define STM_SLOTS_PER_PACKET 8

#define PACKET_BYTES 64


typedef struct {
    u8 *buffer_base;       // physical address
    u32 buffer_size;
    u32 half_size;
    u32 current_half;       // 0 or 1
    u8 *last_packet;
    volatile u32 *dma_ctrl; // DMA registers at fixed addresses
} dma_stream_t;

typedef void (*packet_parser_t)(u8 *packet);

/* ---------------------------------------------------------------- */
/* HEX PRINTING HELPERS */

void putnum(u32 num)
{
    char buf[9];  /* 8 hex digits + null terminator */
    for (int i = 0; i < 8; i++) {
        u32 nibble = (num >> (28 - 4*i)) & 0xF;
        buf[i] = (nibble < 10) ? ('0' + nibble) : ('A' + (nibble - 10));
    }
    buf[8] = 0;
    print(buf);
}

void putnum64(u64 num)
{
    char buf[17];  /* 16 hex digits + null terminator */
    for (int i = 0; i < 16; i++) {
        u64 nibble = (num >> (60 - 4*i)) & 0xFULL;
        buf[i] = (nibble < 10) ? ('0' + nibble) : ('A' + (nibble - 10));
    }
    buf[16] = 0;
    print(buf);
}

/* ---------------------------------------------------------------- */
/* DMA HELPERS */

static inline void write_dma(volatile unsigned int *base, int offset, unsigned int val) {
    Xil_Out32((UINTPTR)base + offset, val);
}

static inline unsigned int read_dma(volatile unsigned int *base, int offset) {
    return Xil_In32((UINTPTR)base + offset);
}


void init_dma(dma_stream_t *stream) {
    write_dma(stream->dma_ctrl, S2MM_CONTROL_REGISTER, RESET_DMA);
}

void dma_wait_half(dma_stream_t *stream) {
    unsigned int status = read_dma(stream->dma_ctrl, S2MM_STATUS_REGISTER);
    // print("Polling...\n\r");
    while (!(status & IOC_IRQ_FLAG) || !(status & IDLE_FLAG)) {
        status = read_dma(stream->dma_ctrl, S2MM_STATUS_REGISTER);
    }
}

void dma_loop_half(dma_stream_t *stream) {
    u32 offset = stream->current_half * stream->half_size;
    u32 dest_addr = offset;
    u32 current_chunk_offset = 0;

    print("Writing transfer address\n\r");
    write_dma(stream->dma_ctrl, S2MM_DST_ADDRESS_REGISTER,
              (unsigned int)(uintptr_t)(stream->buffer_base + offset));
    print("Setting up interrupts and run bit\n\r");
    write_dma(stream->dma_ctrl, S2MM_CONTROL_REGISTER, RUN_DMA | ENABLE_ALL_IRQ);
    print("Writing half size\n\r");
    write_dma(stream->dma_ctrl, S2MM_BUFF_LENGTH_REGISTER, CHUNK_SIZE);

    while (current_chunk_offset < stream->half_size) {
        // Waiting for chunk, clearing interrupt on complete
        dma_wait_half(stream);

        write_dma(stream->dma_ctrl, S2MM_STATUS_REGISTER, IOC_IRQ_FLAG);
        // print("Chunk complete, moving to next one...\n\r");

        // Move to next chunk, write new address
        current_chunk_offset += CHUNK_SIZE;
        // Note: True if DDR < 4GB
        dest_addr = (unsigned int)(uintptr_t)(stream->buffer_base + offset + current_chunk_offset);
        write_dma(stream->dma_ctrl, S2MM_DST_ADDRESS_REGISTER, dest_addr);

        // TODO: Not needed? transfer gets relaunched with length
        // print("Relaunching transfer for next chunk\n\r");
        // write_dma(stream->dma_ctrl, S2MM_CONTROL_REGISTER, RUN_DMA | ENABLE_ALL_IRQ);

        // Write transfer length
        write_dma(stream->dma_ctrl, S2MM_BUFF_LENGTH_REGISTER, CHUNK_SIZE);
    }
}

void swap_half(dma_stream_t *stream) {
    print("Swapping halves\n\r");
    stream->current_half ^= 1;
    stream->last_packet = stream->buffer_base + stream->current_half * stream->half_size;
}

void process_dma_half(dma_stream_t *stream, packet_parser_t parser)
{
    print("Processing...\n\r");
    u8  *base = stream->last_packet;
    u32 packets = stream->half_size / 64;

    for (u32 i = 0; i < packets; i++) {
        u8 *packet = base + (i * 64);
        parser(packet);
    }

    // u32 beats = stream->half_size / 8;
    // u64 *data = (u64 *)base;
    // for (u32 i = 0; i < beats; i++) {
    //     u64 beat = data[i];
    //     print("Parsing from beat: ");
    //     putnum64(beat);
    //     print("\n\r");
    // }
}

/* ---------------------------------------------------------------- */
/* ETM/STM DECODING */

static void decode_elements(u32 atom_elts, u32 atom_nb, char *str)
{
    for (int i = atom_nb - 1; i >= 0; i--) {
        str[atom_nb - 1 - i] = ((atom_elts >> i) & 1) ? 'E' : 'N';
    }
    str[atom_nb] = 0;
}

static void parse_etm_packet(u8 *slot_bytes)
{
    u64 addr = 0;
    u32 elts = 0;
    u8 nb = 0;
    u8 atom_valid = 0;
    u8 exc_valid = 0;
    char elts_str[25];  // 24 max + null

    // Little-endian assemble
    addr =  ((u64)slot_bytes[0]) |
            ((u64)slot_bytes[1] << 8) |
            ((u64)slot_bytes[2] << 16) |
            ((u64)slot_bytes[3] << 24) |
            ((u64)slot_bytes[4] << 32) |
            ((u64)slot_bytes[5] << 40) |
            ((u64)slot_bytes[6] << 48) |
            ((u64)slot_bytes[7] << 56);

    elts =  slot_bytes[8] | (slot_bytes[9] << 8) | ((slot_bytes[10] & 0x0F) << 16);
    nb = (slot_bytes[10] >> 4) & 0x1F;
    atom_valid = (slot_bytes[11] >> 1) & 1;
    exc_valid = (slot_bytes[11] >> 0) & 1;

    // if (atom_valid || exc_valid) {
    //     print("Addr=0x");
    //     putnum((u32)(addr >> 32));
    //     putnum((u32)(addr & 0xFFFFFFFF));

    //     if (exc_valid) {
    //         print(" Exception\n\r");
    //     } else if (atom_valid) {
    //         decode_elements(elts, nb, elts_str);
    //         print("  ");
    //         print(elts_str);
    //         print("\n\r");
    //     }
    // } else {
    //     // print("Not a valid atom or exception packet\n\r");
    // }
}

static void parse_stm_packet(u8 *packet)
{
    for (int s = 0; s < STM_SLOTS_PER_PACKET; s++) {
        u8 *slot = &packet[s * STM_SLOT_BYTES];

        // Extract valid bit (LSB of first byte)
        u8 valid = slot[0] & 0x1;

        if (valid) {
            // Reconstruct 63-bit payload (bits 1..7 of slot[0] + slot[1..7])
            u64 payload = 0;
            payload |= (u64)(slot[0] & 0xFE); // bits 1..7 of first byte
            for (int i = 1; i < 8; i++) {
                payload |= (((u64)slot[i] & 0xF0) >> 4) << (56 - (8 * i));
                payload |= (((u64)slot[i] & 0xF)) << (60 - (8 * i));
            }

            print("Slot ");
            putnum(s);
            print(": Payload=0x");
            putnum64(payload);
            print("\n\r");
        } else {
            // print("Slot ");
            // putnum(s);
            // print(": invalid\n\r");
        }
    }
}

/* ---------------------------------------------------------------- */
/* MAIN LOGIC */

void disable_caches() {
    Xil_DCacheDisable();
    Xil_ICacheDisable();
}


int main() {
    disable_caches();
    print("Hello from Microblaze-V for DMA CoreSight read!\n\r");

    dma_stream_t etm_stream = {0}, stm_stream = {0};

    // ETM Info
    print("Storing ETM info\n\r");
    etm_stream.buffer_base = (u8 *)DDR_BASE; // ETM DDR buffer
    etm_stream.buffer_size = S2MM_SIZE;
    etm_stream.half_size = S2MM_SIZE / 2;
    etm_stream.current_half = 0;
    etm_stream.last_packet = etm_stream.buffer_base;
    etm_stream.dma_ctrl = (u32 *)ETM0_DMA_REG_BASE; // ETM DMA regs

    // STM Info
    print("Storing STM info\n\r");
    stm_stream.buffer_base = (u8 *)(DDR_BASE + S2MM_SIZE);
    stm_stream.buffer_size = S2MM_SIZE;
    stm_stream.half_size = S2MM_SIZE / 2;
    stm_stream.current_half = 0;
    stm_stream.last_packet = stm_stream.buffer_base;
    stm_stream.dma_ctrl = (u32 *)STM_DMA_REG_BASE; // STM DMA regs

    print("Resetting both controllers\n\r");
    init_dma(&etm_stream);
    init_dma(&stm_stream);

    while (1) {
        print("----- ETM -----\n\r");
        dma_loop_half(&etm_stream);
        print("Processing ETM DMA...\n\r");
        process_dma_half(&etm_stream, parse_etm_packet);
        swap_half(&etm_stream);

        print("----- STM -----\n\r");
        dma_loop_half(&stm_stream);
        print("Processing STM DMA...\n\r");
        process_dma_half(&stm_stream, parse_stm_packet);
        swap_half(&stm_stream);
    }

    return 0;
}
