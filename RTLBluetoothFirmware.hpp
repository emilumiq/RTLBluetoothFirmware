// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

// Uploads RTL8761BU firmware, then releases the device for bluetoothd (BlueToolFixup).
// Interrupt reads stay async: sync io() must not carry a timeout on interrupt endpoints.

#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOCommandGate.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/usb/IOUSBHostDevice.h>
#include <IOKit/usb/IOUSBHostInterface.h>
#include <IOKit/usb/IOUSBHostPipe.h>
#include <libkern/OSByteOrder.h>

#define DRV "RTLBluetoothFirmware"

#define HCI_OP_READ_LOCAL_VERSION   0x1001
#define HCI_OP_READ_BD_ADDR         0x1009
#define HCI_OP_RESET                0x0C03
#define RTL_MANUFACTURER_ID         0x005D

#define RTL_OP_READ_ROM_VERSION     0xFC6D
#define RTL_OP_DOWNLOAD_FW          0xFC20
#define RTL_OP_DROP_FW              0xFC66

#define HCI_EVT_COMMAND_COMPLETE    0x0E
#define HCI_EVT_COMMAND_STATUS      0x0F

#define RTL_FRAG_LEN                252
#define RTL_EPATCH_HEADER_LEN       14
#define RTL_EXT_SIG_LEN             4
#define RTL8761B_PROJECT_ID         14

// ROM identity (btrtl.c ic_id_table, 8761BU HCI_USB).
#define RTL8761BU_ROM_LMP_SUBVER    0x8761
#define RTL8761BU_ROM_HCI_REV       0x000B
#define RTL8761BU_ROM_HCI_VER       0x0A

// bmRequestType 0x20 (class, host->device), bRequest 0, wValue 0, wIndex 0
#define HCI_CTRL_REQ_TYPE           0x20
#define HCI_CTRL_REQ                0x00

// Chip may stay silent for tens of seconds after a warm reboot; retry before declaring wedge.
#define EVT_BUF_CAP                 280
#define EVT_TIMEOUT_MS              3000
#define EVT_MAX_ATTEMPTS            32
#define HCI_CTRL_TIMEOUT_MS         5000
#define READY_MAX_ATTEMPTS          4
#define FRAG_MAX_ATTEMPTS           2

#pragma pack(push, 1)

struct RtlLocalVersion {
    uint8_t  hciVer;
    uint16_t hciRev;
    uint8_t  lmpVer;
    uint16_t manufacturer;
    uint16_t lmpSubver;
};

#pragma pack(pop)

class RTLBluetoothFirmware : public IOService {
    OSDeclareDefaultStructors(RTLBluetoothFirmware)

public:
    bool    start(IOService *provider)  override;
    void    stop(IOService *provider)   override;
    void    free()                      override;

private:
    IOUSBHostDevice          *m_device     = nullptr;
    IOUSBHostInterface       *m_interface  = nullptr;
    IOUSBHostPipe            *m_intInPipe  = nullptr;
    IOBufferMemoryDescriptor *m_evtBuf     = nullptr;
    bool                      m_evtBufPrepared = false;
    uint32_t                  m_evtMaxPacket   = 16;
    uint32_t                  m_ctrlTimeoutMs  = HCI_CTRL_TIMEOUT_MS;
    uint32_t                  m_evtTimeoutMs   = EVT_TIMEOUT_MS;
    bool                      m_fwActive       = false;
    bool                      m_acceptedExisting = false;
    uint8_t                   m_bdAddr[6]      = {};
    uint32_t                  m_uploadAttempts = 0;

    IOWorkLoop               *m_workLoop   = nullptr;
    IOCommandGate            *m_cmdGate    = nullptr;
    bool                      m_evtInFlight = false;
    IOReturn                  m_evtStatus   = kIOReturnSuccess;
    uint32_t                  m_evtActualLen = 0;

    IOReturn    runFirmwareUpload();
    bool        isRomMode(const RtlLocalVersion &v) const;
    IOReturn    ensureRomMode(RtlLocalVersion *out);
    IOReturn    dropFwToRom(int maxAttempts);
    IOReturn    readLocalVersionRetry(RtlLocalVersion *out, int maxAttempts);
    IOReturn    readBdAddr(uint8_t out[6]);
    void        drainStaleEvents();
    void        clearExternalDongleFailed();
    IOReturn    setupEventTransport();
    void        bestEffortShutdownFw(IOService *provider);

    IOReturn    openUSB(IOService *provider);
    bool        findHCIInterface();
    bool        findInterruptInPipe();
    void        closeUSB();

    IOReturn    hciCmd(uint16_t opcode, const void *params, uint8_t paramLen);
    IOReturn    hciEvt(uint8_t *buf, uint32_t bufCap, uint32_t *outLen);
    IOReturn    gatedEvtRead(void *, void *, void *, void *);
    static void evtCompletion(void *owner, void *parameter,
                              IOReturn status, uint32_t bytesTransferred);

    // Raw event on success: [0]=0x0E [1]=plen [2]=numCmds [3..4]=opcode [5]=status [6...]=params
    IOReturn    hciCmdSync(uint16_t opcode, const void *params, uint8_t paramLen,
                           uint8_t *evtBuf, uint32_t evtCap, uint32_t *evtLen);

    IOReturn    readLocalVersion(RtlLocalVersion *out);
    IOReturn    rtlReadRomVersion(uint8_t *outVersion);
    IOReturn    buildDownloadImage(uint8_t romVersion, uint8_t **outBuf, uint32_t *outLen);
    IOReturn    rtlDownload(const uint8_t *data, uint32_t len);
};
