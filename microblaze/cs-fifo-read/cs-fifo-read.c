#include "bspconfig.h"
#include "xil_printf.h"
#include "xparameters.h"
#include "xil_io.h"
#include "xil_cache.h"

#define STM_FIFO_CONTROL   0x80020000U  // S_AXI control for STM
#define STM_FIFO_BASE      0x80030000U  // AXI4-FULL data

#define ETM0_FIFO_CONTROL   0x80040000U  // S_AXI control for STM
#define ETM0_FIFO_BASE      0x80010000U  // AXI4-FULL data


#define FIFO_RDFO(base) ((base) + 0x1C)   // Occupancy (from AXI-Lite base)
#define FIFO_RLR(base)  ((base) + 0x24)   // Length    (from AXI-Lite base)
#define FIFO_RDFD(base) ((base) + 0x1000) // Data      (from AXI4 base)

#define WORDS_PER_PACKET 16   /* 512 bits / 32 bits */

#define ETM_SLOTS_PER_PACKET 4
#define ETM_SLOT_BYTES 12

#define STM_SLOT_BYTES 8
#define STM_SLOTS 8
#define STM_PACKET_BYTES 64

void disable_caches() {
    Xil_DCacheDisable();
    Xil_ICacheDisable();
}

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


void printhex_512(u8* packet) {
    u32 *buf32 = (u32*)packet;
    for (int i = 0; i < WORDS_PER_PACKET; i++) {
        putnum(buf32[i]);
        print("\n\r");
    }
}

static void decode_elements(u32 atom_elts, u32 atom_nb, char *str)
{
    for (int i = atom_nb - 1; i >= 0; i--) {
        str[atom_nb - 1 - i] = ((atom_elts >> i) & 1) ? 'E' : 'N';
    }
    str[atom_nb] = 0;
}

/* ---------------------------------------------------------------- */
/* ETM DECODING */

static void parse_etm_slot(u8 *slot_bytes)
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

    if (atom_valid || exc_valid) {
        print("Addr=0x");
        putnum((u32)(addr >> 32));
        putnum((u32)(addr & 0xFFFFFFFF));

        if (exc_valid) {
            print(" Exception\n\r");
        } else if (atom_valid) {
            decode_elements(elts, nb, elts_str);
            print("  ");
            print(elts_str);
            print("\n\r");
        }
    } else {
        print("Not a valid atom or exception packet\n\r");
    }
}

/* ---------------------------------------------------------------- */
/* STM DECODING */

static void parse_stm_packet(u8 *packet)
{
    for (int s = 0; s < STM_SLOTS; s++) {
        u64 payload = 0;
        u8 *slot = &packet[s * STM_SLOT_BYTES];
        u8 valid = slot[0] & 1;

        if (valid) {
            // reconstruct payload little-endian
            payload = ((u64)(slot[0] & 0xFE)) >> 1;
            for (int i = 1; i < 8; i++) {
                payload |= ((u64)slot[i]) << (8*i);
            }

            print("Slot ");
            putnum(s);
            print(": Payload=0x");
            putnum((u32)(payload >> 32));
            putnum((u32)(payload & 0xFFFFFFFF));
            print("\n\r");
        } else {
            // print("No valid payload\n\r");
        }
    }
}

/* PACKET FROM FIFO */


/* Read exact number of bytes from FIFO */
static inline void read_bytes_from_fifo(uint32_t base, uint8_t *buf, uint32_t length_bytes) {
    uint32_t words = (length_bytes + 3) / 4;
    uint32_t *buf32 = (uint32_t*)buf;
    print("0x");
    for (uint32_t i = 0; i < words; i++) {
        buf32[i] = Xil_In32(FIFO_RDFD(base));
        putnum(buf32[i]);
    }
    print("\n\r");
}

static inline void read_512b_packet(uint32_t base, u8 *buf)
{
    u32 *buf32 = (u32*)buf;
    for (int i = 0; i < WORDS_PER_PACKET; i++) {
        buf32[i] = Xil_In32(FIFO_RDFD(base));
    }
}

int main()
{
    disable_caches();
    print("ETM/STM MicroBlaze decoder started\n\r");

    u8 packet[64];  // 512 bits
    u32 etm_counter = 0;
    u32 stm_counter = 0;

    while (1) {

        print("--------------------\n\r");

        /* ETM FIFO */
        u32 etm_occ = Xil_In32(FIFO_RDFO(ETM0_FIFO_CONTROL));
        while (etm_occ != 0) {
            print("ETM Occupancy:");
            putnum(etm_occ);
            print("\n\r");

            /* Read packet length (bytes) — valid for ONE packet */
            u32 length_etm = Xil_In32(FIFO_RLR(ETM0_FIFO_CONTROL));

            /* Defensive check: STM packets are fixed at 64 bytes */
            if (length_etm != STM_PACKET_BYTES) {
                print("ETM unexpected length: ");
                putnum(length_etm);
                print("\n\r");
            } else {
                print("ETM expected length: ");
                putnum(length_etm);
                print("\n\r");
            }

            read_bytes_from_fifo(ETM0_FIFO_BASE, packet, length_etm);

            print("ETM - ");
            for (int s = 0; s < ETM_SLOTS_PER_PACKET; s++) {
                parse_etm_slot(&packet[s*ETM_SLOT_BYTES]);
            }

            etm_occ = Xil_In32(FIFO_RDFO(ETM0_FIFO_CONTROL));
        }


        /* STM FIFO */
        u32 stm_occ = Xil_In32(FIFO_RDFO(STM_FIFO_CONTROL));
        while (stm_occ != 0) {

            print("STM Occupancy:");
            putnum(stm_occ);
            print("\n\r");

            /* Read packet length (bytes) — valid for ONE packet */
            u32 length_stm = Xil_In32(FIFO_RLR(STM_FIFO_CONTROL));

            /* Defensive check: STM packets are fixed at 64 bytes */
            if (length_stm != STM_PACKET_BYTES) {
                print("STM unexpected length: ");
                putnum(length_stm);
                print("\n\r");
            } else {
                print("STM expected length: ");
                putnum(length_stm);
                print("\n\r");
            }

            read_bytes_from_fifo(STM_FIFO_BASE, packet, length_stm);

            /* Decode */
            parse_stm_packet(packet);

            /* Refresh occupancy */
            stm_occ = Xil_In32(FIFO_RDFO(STM_FIFO_CONTROL));
        }
    }
    return 0;
}
