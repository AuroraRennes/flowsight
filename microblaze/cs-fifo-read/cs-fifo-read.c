#include "xparameters.h"
#include "xllfifo.h"
#include "xstatus.h"


#define WORDS_PER_PACKET 16   /* 512 bits / 32 bits */

#define ETM_SLOTS_PER_PACKET 4
#define ETM_SLOT_BYTES 12

#define STM_SLOT_BYTES 8
#define STM_SLOTS 8
#define STM_PACKET_BYTES 64

// /* ---------------------------------------------------------------- */
// /* ETM DECODING */

// static void parse_etm_slot(u8 *slot_bytes)
// {
//     u64 addr = 0;
//     u32 elts = 0;
//     u8 nb = 0;
//     u8 atom_valid = 0;
//     u8 exc_valid = 0;
//     char elts_str[25];  // 24 max + null

//     // Little-endian assemble
//     addr =  ((u64)slot_bytes[0]) |
//             ((u64)slot_bytes[1] << 8) |
//             ((u64)slot_bytes[2] << 16) |
//             ((u64)slot_bytes[3] << 24) |
//             ((u64)slot_bytes[4] << 32) |
//             ((u64)slot_bytes[5] << 40) |
//             ((u64)slot_bytes[6] << 48) |
//             ((u64)slot_bytes[7] << 56);

//     elts =  slot_bytes[8] | (slot_bytes[9] << 8) | ((slot_bytes[10] & 0x0F) << 16);
//     nb = (slot_bytes[10] >> 4) & 0x1F;
//     atom_valid = (slot_bytes[11] >> 1) & 1;
//     exc_valid = (slot_bytes[11] >> 0) & 1;

//     if (atom_valid || exc_valid) {
//         print("Addr=0x");
//         putnum((u32)(addr >> 32));
//         putnum((u32)(addr & 0xFFFFFFFF));

//         if (exc_valid) {
//             print(" Exception\n\r");
//         } else if (atom_valid) {
//             decode_elements(elts, nb, elts_str);
//             print("  ");
//             print(elts_str);
//             print("\n\r");
//         }
//     } else {
//         print("Not a valid atom or exception packet\n\r");
//     }
// }

// /* ---------------------------------------------------------------- */
// /* STM DECODING */

// static void parse_stm_packet(u8 *packet)
// {
//     for (int s = 0; s < STM_SLOTS; s++) {
//         u64 payload = 0;
//         u8 *slot = &packet[s * STM_SLOT_BYTES];
//         u8 valid = slot[0] & 1;

//         if (valid) {
//             // reconstruct payload little-endian
//             payload = ((u64)(slot[0] & 0xFE)) >> 1;
//             for (int i = 1; i < 8; i++) {
//                 payload |= ((u64)slot[i]) << (8*i);
//             }

//             print("Slot ");
//             putnum(s);
//             print(": Payload=0x");
//             putnum((u32)(payload >> 32));
//             putnum((u32)(payload & 0xFFFFFFFF));
//             print("\n\r");
//         } else {
//             // print("No valid payload\n\r");
//         }
//     }
// }

#define WORD_SIZE 4			/* Size of words in bytes */

XLlFifo ETMFifo;
XLlFifo STMFifo;

u32 ETMHead[16];
u32 STMHead[16];

int RxPopPacket(XLlFifo *InstancePtr, u32 *DestinationBuffer)
{
    u32 i;
    u32 RxWord;
    static u32 ReceiveLength;
    static u32 Occupancy;

    // xil_printf("  [+] Receiving data ....\n\r");
    Occupancy = XLlFifo_iRxOccupancy(InstancePtr);

    if (!Occupancy) {
        // FIFO empty
        // xil_printf("  [!] Empty FIFO...\n\r");
        return XST_NO_DATA;
    }

    xil_printf("Occupancy: %d\n\r", Occupancy);
    ReceiveLength = (XLlFifo_iRxGetLen(InstancePtr))/WORD_SIZE;
    xil_printf("Receive Length: %d\n\r", ReceiveLength);

    // Pop a single packet from RX
    for (i=0; i< ReceiveLength; i++) {
        RxWord = XLlFifo_RxGetWord(InstancePtr);
        *(DestinationBuffer + i) = RxWord;
    }

    return XST_SUCCESS;
}


int InitFifo(XLlFifo *InstancePtr, XLlFifo_Config *ConfigPtr, u32 BaseAddress) {
    int Status = XST_SUCCESS;

    ConfigPtr = XLlFfio_LookupConfig(BaseAddress);
    if (ConfigPtr) {
        xil_printf("[+] FIFO config loaded\n\r");
    } else {
        xil_printf("[!] No config for FIFO\n\r");
    }

    xil_printf("ETM0 Config base address: 0x%x\n\r", ConfigPtr->BaseAddress);
    xil_printf("Instance pointer: 0x%x\n\r", InstancePtr);

    Status = XLlFifo_CfgInitialize(InstancePtr, ConfigPtr, ConfigPtr->BaseAddress);
    if(Status == XST_SUCCESS) {
        xil_printf("[+] Initialization of FIFO complete\n\r");
    } else {
        xil_printf("[!] Initialization of FIFO failed\n\r");
    }

    /* Check for the Reset value */
    Status = XLlFifo_Status(InstancePtr);
    XLlFifo_IntClear(&ETMFifo, 0xffffffff);
    Status = XLlFifo_Status(InstancePtr);
    if(Status != 0x0) {
        xil_printf("[!] FIFO Reset ERROR:  value of ISR0: 0x%x\t"
                "Expected : 0x0\n\r",
                XLlFifo_Status(InstancePtr));
        return XST_FAILURE;
    }

    return XST_SUCCESS;
}


int main() {
    XLlFifo_Config *ETMConfig;
    XLlFifo_Config *STMConfig;

    int Status;
    Status = XST_SUCCESS;

    xil_printf("--- Entering main() ---\n\r");

    ETMConfig = XLlFfio_LookupConfig(XPAR_AXI_FIFO_MM_ETM0_BASEADDR);

    Status = InitFifo(&ETMFifo, ETMConfig, XPAR_AXI_FIFO_MM_ETM0_BASEADDR);
    Status = InitFifo(&STMFifo, STMConfig, XPAR_AXI_FIFO_MM_STM_BASEADDR);

    while (1) {
        Status = RxPopPacket(&ETMFifo, ETMHead);
        if (Status == XST_SUCCESS) {
            xil_printf("Popped a packet from ETM0 FIFO: ");
            for (int i = 0; i < 16; i++) {
                xil_printf("0x%08X ", ETMHead[i]);
            }
            xil_printf("\n\r");
        }

        Status = RxPopPacket(&STMFifo, STMHead);
        if (Status == XST_SUCCESS) {
            xil_printf("Popped a packet from STM0 FIFO: ");
            for (int i = 0; i < 16; i++) {
                xil_printf("0x%08X ", STMHead[i]);
            }
            xil_printf("\n\r");
        }
    }

    xil_printf("--- Exiting main() ---\n\r");

    return XST_SUCCESS;
}