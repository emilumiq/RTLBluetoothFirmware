// SPDX-License-Identifier: GPL-2.0-or-later

#include "RTLBluetoothFirmware.hpp"
#include "RTLFirmwareData.hpp"
#include <kern/clock.h>
#include <kern/thread_call.h>
#include <pexpert/pexpert.h>

#define super IOService
OSDefineMetaClassAndStructors(RTLBluetoothFirmware, IOService)

// Bounded: a port reset does not power-cycle the chip, so it may never clear the wedge.
static int s_usbResetCount = 0;
static const int kMaxUsbResets = 6;

// reset() must not run on the port workloop or the start thread: it terminates our subtree.
static void rtlUsbResetCall(thread_call_param_t param0, thread_call_param_t param1)
{
    IOUSBHostDevice *dev = (IOUSBHostDevice *)param0;
    IOLog(DRV ": USB reset (delayed, from failure path)\n");
    if (dev) {
        dev->reset();
        dev->release();
    }
    if (param1)
        thread_call_free((thread_call_t)param1);
}

bool RTLBluetoothFirmware::start(IOService *provider)
{
    char flag[8];
    if (PE_parse_boot_argn("-rtlbtoff", flag, sizeof(flag))) {
        IOLog(DRV ": disabled by -rtlbtoff boot-arg\n");
        return false;
    }

    IOLog(DRV ": start — TP-Link UB500 (RTL8761BU) firmware loader\n");

    if (!super::start(provider)) {
        IOLog(DRV ": super::start failed\n");
        return false;
    }

    IOReturn ret = openUSB(provider);
    if (ret == kIOReturnSuccess) {
        ret = runFirmwareUpload();
    }
    closeUSB();

    if (ret != kIOReturnSuccess) {
        // Wedged CPU ignores HCI after warm reboot; a port reset re-enumerates and start() runs again.
        IOUSBHostDevice *dev = OSDynamicCast(IOUSBHostDevice, provider);
        if (dev && s_usbResetCount < kMaxUsbResets) {
            s_usbResetCount++;
            IOLog(DRV ": upload failed (0x%08X) — USB reset %d/%d scheduled\n",
                  ret, s_usbResetCount, kMaxUsbResets);
            dev->retain();
            thread_call_t tc = thread_call_allocate(
                &rtlUsbResetCall, (thread_call_param_t)dev);
            if (tc) {
                uint64_t deadline = 0;
                clock_interval_to_deadline(2000, kMillisecondScale, &deadline);
                thread_call_enter1_delayed(tc, (thread_call_param_t)tc, deadline);
            } else {
                dev->release();
            }
            return false;   // this nub is being terminated; a new one matches us
        }
        IOLog(DRV ": firmware upload FAILED: 0x%08X\n", ret);
        setProperty("RTL-Status", "firmware upload FAILED");
        setProperty("RTL-uploadError", ret);
        registerService();
        return true;
    }

    s_usbResetCount = 0;
    clearExternalDongleFailed();

    // Handles are closed above; stay attached passively for ioreg diagnostics.
    setProperty("RTL-Status", "firmware uploaded");
    setProperty("RTL-acceptedExisting", m_acceptedExisting ? "yes" : "no");
    setProperty("RTL-uploadAttempts", m_uploadAttempts);
    {
        char addr[18];
        snprintf(addr, sizeof(addr), "%02X:%02X:%02X:%02X:%02X:%02X",
                 m_bdAddr[0], m_bdAddr[1], m_bdAddr[2],
                 m_bdAddr[3], m_bdAddr[4], m_bdAddr[5]);
        setProperty("RTL-bdAddr", addr);
    }
    IOLog(DRV ": done — device released for the Bluetooth stack\n");
    registerService();
    return true;
}

void RTLBluetoothFirmware::clearExternalDongleFailed()
{
    // A failed boot init leaves this set in NVRAM; bluetoothd then skips the
    // external-dongle search on every restart until OpenCore reseeds it.
    OSDictionary *match = IOService::serviceMatching("IODTNVRAM");
    if (!match)
        return;
    IOService *nvram = IOService::copyMatchingService(match);
    match->release();
    if (!nvram)
        return;
    uint8_t zero = 0;
    OSData *data = OSData::withBytes(&zero, 1);
    if (data) {
        nvram->setProperty("bluetoothExternalDongleFailed", data);
        data->release();
    }
    nvram->release();
}

void RTLBluetoothFirmware::stop(IOService *provider)
{
    // Drop firmware to ROM at shutdown so the next boot starts clean.
    if (m_fwActive)
        bestEffortShutdownFw(provider);
    closeUSB();
    super::stop(provider);
}

void RTLBluetoothFirmware::free()
{
    closeUSB();
    super::free();
}

bool RTLBluetoothFirmware::isRomMode(const RtlLocalVersion &v) const
{
    return v.lmpSubver == RTL8761BU_ROM_LMP_SUBVER &&
           v.hciRev    == RTL8761BU_ROM_HCI_REV   &&
           v.hciVer    == RTL8761BU_ROM_HCI_VER;
}

IOReturn RTLBluetoothFirmware::readLocalVersionRetry(RtlLocalVersion *out,
                                                     int maxAttempts)
{
    IOReturn ret = kIOReturnTimeout;
    for (int attempt = 0; attempt < maxAttempts; attempt++) {
        if (attempt > 0)
            IOSleep(1000);
        ret = readLocalVersion(out);
        if (ret == kIOReturnSuccess)
            return ret;
        IOLog(DRV ": Read Local Version attempt %d/%d failed: 0x%08X\n",
              attempt + 1, maxAttempts, ret);
    }
    return ret;
}

IOReturn RTLBluetoothFirmware::dropFwToRom(int maxAttempts)
{
    IOReturn ret = hciCmd(RTL_OP_DROP_FW, nullptr, 0);
    if (ret != kIOReturnSuccess)
        IOLog(DRV ": drop-fw (0xFC66) send failed: 0x%08X\n", ret);
    IOSleep(300);

    RtlLocalVersion ver = {};
    ret = readLocalVersionRetry(&ver, maxAttempts);
    if (ret == kIOReturnSuccess && isRomMode(ver))
        return kIOReturnSuccess;
    return (ret == kIOReturnSuccess) ? kIOReturnIOError : ret;
}

// Wait for the chip to answer HCI, then get it into ROM mode.
IOReturn RTLBluetoothFirmware::ensureRomMode(RtlLocalVersion *out)
{
    uint32_t savedCtrl = m_ctrlTimeoutMs;
    m_ctrlTimeoutMs = 1500;
    IOReturn ret = readLocalVersionRetry(out, READY_MAX_ATTEMPTS);
    m_ctrlTimeoutMs = savedCtrl;
    if (ret != kIOReturnSuccess) {
        IOLog(DRV ": chip never answered HCI Read Local Version\n");
        return ret;
    }
    IOLog(DRV ": hci_ver=0x%02X hci_rev=0x%04X lmp_subver=0x%04X mfr=0x%04X\n",
          out->hciVer, out->hciRev, out->lmpSubver, out->manufacturer);

    if (isRomMode(*out))
        return kIOReturnSuccess;

    if (out->manufacturer != RTL_MANUFACTURER_ID) {
        IOLog(DRV ": unknown chip (manufacturer 0x%04X) — not RTL8761BU fw\n",
              out->manufacturer);
        return kIOReturnUnsupported;
    }

    for (int cycle = 0; cycle < 3; cycle++) {
        IOLog(DRV ": patched fw running — drop-fw cycle %d\n", cycle + 1);
        ret = dropFwToRom(6);
        if (ret == kIOReturnSuccess) {
            ret = readLocalVersion(out);
            return ret;
        }
    }

    // Accept running patched fw only if BD_ADDR answers; never hand over a half-reset chip.
    IOLog(DRV ": chip did not return to ROM mode — probing BD_ADDR\n");
    ret = readBdAddr(m_bdAddr);
    if (ret == kIOReturnSuccess) {
        IOLog(DRV ": leaving existing patched fw in place (BD_ADDR ok)\n");
        m_acceptedExisting = true;
        m_fwActive = true;
        return kIOReturnSuccess;
    }
    IOLog(DRV ": BD_ADDR unreadable (0x%08X) — controller not handed over\n", ret);
    return ret;
}

IOReturn RTLBluetoothFirmware::readBdAddr(uint8_t out[6])
{
    uint8_t  evt[EVT_BUF_CAP] = {};
    uint32_t len = 0;

    IOReturn ret = hciCmdSync(HCI_OP_READ_BD_ADDR, nullptr, 0,
                              evt, sizeof(evt), &len);
    if (ret != kIOReturnSuccess)
        return ret;
    if (len < 12)
        return kIOReturnUnderrun;

    memcpy(out, evt + 6, 6);
    bool zero = true;
    for (int i = 0; i < 6; i++)
        zero = zero && (out[i] == 0);
    return zero ? kIOReturnIOError : kIOReturnSuccess;
}

void RTLBluetoothFirmware::drainStaleEvents()
{
    uint32_t saved = m_evtTimeoutMs;
    m_evtTimeoutMs = 300;
    uint8_t  evt[EVT_BUF_CAP];
    uint32_t len = 0;
    int drained = 0;
    while (drained < 32 &&
           hciEvt(evt, sizeof(evt), &len) == kIOReturnSuccess)
        drained++;
    m_evtTimeoutMs = saved;
    if (drained > 0)
        IOLog(DRV ": drained %d stale event(s) from previous session\n", drained);
}

IOReturn RTLBluetoothFirmware::runFirmwareUpload()
{
    drainStaleEvents();

    RtlLocalVersion ver = {};
    IOReturn ret = ensureRomMode(&ver);
    if (ret != kIOReturnSuccess)
        return ret;

    if (m_acceptedExisting)
        return kIOReturnSuccess;

    if (!isRomMode(ver)) {
        ret = readLocalVersion(&ver);
        if (ret != kIOReturnSuccess || !isRomMode(ver))
            return (ret != kIOReturnSuccess) ? ret : kIOReturnIOError;
    }

    uint8_t romVersion = 0;
    for (int attempt = 0; attempt < 3; attempt++) {
        ret = rtlReadRomVersion(&romVersion);
        if (ret == kIOReturnSuccess)
            break;
        IOSleep(500);
    }
    if (ret != kIOReturnSuccess) {
        IOLog(DRV ": read ROM version failed: 0x%08X\n", ret);
        return ret;
    }
    IOLog(DRV ": rom_version=0x%02X (patch chip id %u)\n",
          romVersion, romVersion + 1);

    uint8_t  *image    = nullptr;
    uint32_t  imageLen = 0;
    ret = buildDownloadImage(romVersion, &image, &imageLen);
    if (ret != kIOReturnSuccess)
        return ret;
    IOLog(DRV ": download image %u bytes (cfg %u bytes appended)\n",
          imageLen, kRtl8761buConfigLen);

    // Partial patch must not be handed over; drop to ROM and re-download once.
    for (int upload = 0; upload < 2; upload++) {
        m_uploadAttempts++;
        ret = rtlDownload(image, imageLen);
        if (ret != kIOReturnSuccess) {
            IOLog(DRV ": download attempt %d failed: 0x%08X\n",
                  upload + 1, ret);
            if (upload == 0 && dropFwToRom(6) == kIOReturnSuccess)
                continue;
            break;
        }

        IOSleep(100);
        ret = readLocalVersionRetry(&ver, 4);
        if (ret != kIOReturnSuccess) {
            IOLog(DRV ": post-download version read failed: 0x%08X\n", ret);
            if (upload == 0 && dropFwToRom(6) == kIOReturnSuccess)
                continue;
            break;
        }
        IOLog(DRV ": post-download fw version 0x%04X%04X\n",
              ver.hciRev, ver.lmpSubver);
        if (isRomMode(ver)) {
            IOLog(DRV ": WARNING — version unchanged, patch not active\n");
            ret = kIOReturnIOError;
            if (upload == 0 && dropFwToRom(6) == kIOReturnSuccess)
                continue;
            break;
        }

        // Hand over only once BD_ADDR answers (bluetoothd marks the dongle failed otherwise).
        ret = readBdAddr(m_bdAddr);
        if (ret != kIOReturnSuccess) {
            IOLog(DRV ": post-download BD_ADDR read failed: 0x%08X\n", ret);
            if (upload == 0 && dropFwToRom(6) == kIOReturnSuccess)
                continue;
            break;
        }

        m_fwActive = true;
        IOFree(image, imageLen);
        return kIOReturnSuccess;
    }

    IOFree(image, imageLen);
    return ret;
}

IOReturn RTLBluetoothFirmware::openUSB(IOService *provider)
{
    m_device = OSDynamicCast(IOUSBHostDevice, provider);
    if (!m_device) {
        IOLog(DRV ": provider is not IOUSBHostDevice\n");
        return kIOReturnBadArgument;
    }

    // bluetoothd may win the open race on replug; wait out its init timeout.
    for (int attempt = 0; attempt < 20; attempt++) {
        if (m_device->open(this))
            break;
        if (attempt == 19) {
            IOLog(DRV ": could not open USB device (exclusive by another client)\n");
            m_device = nullptr;
            return kIOReturnExclusiveAccess;
        }
        IOSleep(500);
    }

    // UB500 (class E0) is not configured by the composite driver; set configuration 1 ourselves.
    for (int attempt = 0; attempt < 24 && !m_interface; attempt++) {
        if (findHCIInterface())
            break;
        if (attempt == 0) {
            IOLog(DRV ": no interface nubs — setting configuration 1\n");
            IOReturn cfgRet = m_device->setConfiguration(1, true);
            if (cfgRet != kIOReturnSuccess)
                IOLog(DRV ": setConfiguration failed: 0x%08X\n", cfgRet);
        }
        IOSleep(250);
    }

    if (!m_interface) {
        IOLog(DRV ": HCI interface (class E0/01/01) not found\n");
        m_device->close(this);
        m_device = nullptr;
        return kIOReturnNotFound;
    }

    if (!findInterruptInPipe()) {
        IOLog(DRV ": interrupt-IN endpoint not found\n");
        closeUSB();
        return kIOReturnNotFound;
    }

    return setupEventTransport();
}

IOReturn RTLBluetoothFirmware::setupEventTransport()
{
    m_workLoop = IOWorkLoop::workLoop();
    if (!m_workLoop) {
        closeUSB();
        return kIOReturnNoMemory;
    }
    m_cmdGate = IOCommandGate::commandGate(this);
    if (!m_cmdGate || m_workLoop->addEventSource(m_cmdGate) != kIOReturnSuccess) {
        IOLog(DRV ": command gate setup failed\n");
        closeUSB();
        return kIOReturnNoMemory;
    }

    m_evtBuf = IOBufferMemoryDescriptor::withCapacity(EVT_BUF_CAP, kIODirectionIn);
    if (!m_evtBuf || m_evtBuf->prepare() != kIOReturnSuccess) {
        IOLog(DRV ": event buffer allocation failed\n");
        closeUSB();
        return kIOReturnNoMemory;
    }
    m_evtBufPrepared = true;

    IOLog(DRV ": USB opened (interrupt-IN maxPacket=%u)\n", m_evtMaxPacket);
    return kIOReturnSuccess;
}

bool RTLBluetoothFirmware::findHCIInterface()
{
    OSIterator *iter = m_device->getChildIterator(gIOServicePlane);
    if (!iter)
        return false;

    OSObject *child;
    while ((child = iter->getNextObject())) {
        IOUSBHostInterface *iface = OSDynamicCast(IOUSBHostInterface, child);
        if (!iface)
            continue;

        const StandardUSB::InterfaceDescriptor *desc = iface->getInterfaceDescriptor();
        if (!desc)
            continue;

        if (desc->bInterfaceClass == 0xE0 &&
            desc->bInterfaceSubClass == 0x01 &&
            desc->bInterfaceProtocol == 0x01)
        {
            if (iface->open(this)) {
                iface->retain();
                m_interface = iface;
            } else {
                IOLog(DRV ": HCI interface found but open failed\n");
            }
            break;
        }
    }
    iter->release();
    return m_interface != nullptr;
}

bool RTLBluetoothFirmware::findInterruptInPipe()
{
    const StandardUSB::ConfigurationDescriptor *cfgDesc =
        m_interface->getConfigurationDescriptor();
    const StandardUSB::InterfaceDescriptor *ifDesc =
        m_interface->getInterfaceDescriptor();
    if (!cfgDesc || !ifDesc)
        return false;

    const StandardUSB::EndpointDescriptor *ep = nullptr;
    while ((ep = StandardUSB::getNextEndpointDescriptor(cfgDesc, ifDesc,
                    reinterpret_cast<const StandardUSB::Descriptor *>(ep)))) {
        bool isIn        = (ep->bEndpointAddress & 0x80) != 0;
        bool isInterrupt = (ep->bmAttributes & 0x03) == 0x03;
        if (isIn && isInterrupt) {
            m_evtMaxPacket = OSSwapLittleToHostInt16(ep->wMaxPacketSize) & 0x07FF;
            if (m_evtMaxPacket == 0 || m_evtMaxPacket > EVT_BUF_CAP)
                m_evtMaxPacket = 16;
            m_intInPipe = m_interface->copyPipe(ep->bEndpointAddress);
            break;
        }
    }
    return m_intInPipe != nullptr;
}

void RTLBluetoothFirmware::closeUSB()
{
    if (m_intInPipe) {
        // Sync abort drains pending completions before the gate is torn down.
        m_intInPipe->abort(IOUSBHostIOSource::kAbortSynchronous);
        OSSafeReleaseNULL(m_intInPipe);
    }
    if (m_evtBuf) {
        if (m_evtBufPrepared) {
            m_evtBuf->complete();
            m_evtBufPrepared = false;
        }
        OSSafeReleaseNULL(m_evtBuf);
    }
    if (m_cmdGate) {
        if (m_workLoop)
            m_workLoop->removeEventSource(m_cmdGate);
        OSSafeReleaseNULL(m_cmdGate);
    }
    OSSafeReleaseNULL(m_workLoop);
    if (m_interface) {
        m_interface->close(this);
        OSSafeReleaseNULL(m_interface);
    }
    if (m_device) {
        m_device->close(this);
        m_device = nullptr;
    }
}

void RTLBluetoothFirmware::bestEffortShutdownFw(IOService *provider)
{
    // HCI reset + verified drop to ROM, ~3 s budget.
    uint32_t savedCtrl = m_ctrlTimeoutMs;
    uint32_t savedEvt  = m_evtTimeoutMs;
    m_ctrlTimeoutMs = 1200;
    m_evtTimeoutMs  = 1200;

    bool openedHere = false;
    bool ready = (m_device != nullptr && m_intInPipe != nullptr);
    if (!ready) {
        m_device = OSDynamicCast(IOUSBHostDevice, provider);
        // bluetoothd may still hold the device at shutdown; retry while it exits.
        for (int attempt = 0; m_device && attempt < 12; attempt++) {
            if (m_device->open(this))
                break;
            IOSleep(250);
            if (attempt == 11)
                m_device = nullptr;
        }
        if (m_device) {
            openedHere = true;
            ready = findHCIInterface() && findInterruptInPipe() &&
                    setupEventTransport() == kIOReturnSuccess;
        }
    }

    if (ready) {
        hciCmd(HCI_OP_RESET, nullptr, 0);
        uint8_t  evt[EVT_BUF_CAP];
        uint32_t len = 0;
        hciEvt(evt, sizeof(evt), &len);
        IOSleep(300);

        bool dropped = false;
        for (int attempt = 0; attempt < 2 && !dropped; attempt++) {
            if (hciCmd(RTL_OP_DROP_FW, nullptr, 0) == kIOReturnSuccess) {
                IOSleep(300);
                RtlLocalVersion ver = {};
                dropped = readLocalVersion(&ver) == kIOReturnSuccess && isRomMode(ver);
            }
            if (!dropped)
                IOSleep(300);
        }
        IOLog(DRV ": shutdown — drop fw to ROM %s\n", dropped ? "ok" : "FAILED");

        StandardUSB::DeviceRequest req = {};
        req.bmRequestType = 0x00;
        req.bRequest      = 0x01;
        req.wValue        = 1;
        req.wIndex        = 0;
        req.wLength       = 0;
        uint8_t  dummy = 0;
        uint32_t transferred = 0;
        m_device->deviceRequest(this, req, &dummy, transferred, m_ctrlTimeoutMs);
    }

    if (openedHere)
        closeUSB();
    m_ctrlTimeoutMs = savedCtrl;
    m_evtTimeoutMs  = savedEvt;
}

IOReturn RTLBluetoothFirmware::hciCmd(uint16_t opcode,
                                      const void *params,
                                      uint8_t paramLen)
{
    uint8_t pkt[3 + 255];
    pkt[0] = (uint8_t)(opcode & 0xFF);
    pkt[1] = (uint8_t)(opcode >> 8);
    pkt[2] = paramLen;
    if (params && paramLen > 0)
        memcpy(pkt + 3, params, paramLen);

    StandardUSB::DeviceRequest req = {};
    req.bmRequestType = HCI_CTRL_REQ_TYPE;
    req.bRequest      = HCI_CTRL_REQ;
    req.wValue        = 0;
    req.wIndex        = 0;
    req.wLength       = (uint16_t)(3 + paramLen);

    uint32_t transferred = 0;
    return m_device->deviceRequest(this, req, pkt, transferred, m_ctrlTimeoutMs);
}

void RTLBluetoothFirmware::evtCompletion(void *owner, void *,
                                         IOReturn status,
                                         uint32_t bytesTransferred)
{
    RTLBluetoothFirmware *me = static_cast<RTLBluetoothFirmware *>(owner);
    me->m_evtStatus    = status;
    me->m_evtActualLen = bytesTransferred;
    me->m_evtInFlight  = false;
    if (me->m_cmdGate)
        me->m_cmdGate->commandWakeup(&me->m_evtInFlight);
}

// On timeout abort and wait for the forced completion before returning.
IOReturn RTLBluetoothFirmware::gatedEvtRead(void *, void *, void *, void *)
{
    IOUSBHostCompletion c;
    c.owner     = this;
    c.action    = &RTLBluetoothFirmware::evtCompletion;
    c.parameter = nullptr;

    m_evtStatus    = kIOReturnTimeout;
    m_evtActualLen = 0;
    m_evtInFlight  = true;

    IOReturn ret = m_intInPipe->io(m_evtBuf, m_evtMaxPacket, &c, 0);
    if (ret != kIOReturnSuccess) {
        m_evtInFlight = false;
        return ret;
    }

    uint64_t deadline = 0;
    clock_interval_to_deadline(m_evtTimeoutMs, kMillisecondScale, &deadline);
    m_cmdGate->commandSleep(&m_evtInFlight, deadline, THREAD_ABORTSAFE);

    if (m_evtInFlight) {
        m_intInPipe->abort(IOUSBHostIOSource::kAbortAsynchronous);
        while (m_evtInFlight)
            m_cmdGate->commandSleep(&m_evtInFlight, THREAD_UNINT);
        return kIOReturnTimeout;
    }

    return m_evtStatus;
}

IOReturn RTLBluetoothFirmware::hciEvt(uint8_t *buf,
                                      uint32_t bufCap,
                                      uint32_t *outLen)
{
    if (!m_intInPipe || !m_evtBuf || !m_cmdGate)
        return kIOReturnNotOpen;

    // Events can span several 16-byte packets; read until header+plen complete.
    uint32_t have = 0;
    while (have < 2 || have < 2u + buf[1]) {
        if (have + m_evtMaxPacket > bufCap)
            return kIOReturnOverrun;

        IOReturn ret = m_cmdGate->runAction(
            OSMemberFunctionCast(IOCommandGate::Action, this,
                                 &RTLBluetoothFirmware::gatedEvtRead),
            nullptr, nullptr, nullptr, nullptr);
        if (ret != kIOReturnSuccess)
            return ret;
        if (m_evtActualLen == 0)
            return kIOReturnUnderrun;

        uint32_t n = m_evtActualLen;
        if (have + n > bufCap)
            n = bufCap - have;
        memcpy(buf + have, m_evtBuf->getBytesNoCopy(), n);
        have += n;
    }

    *outLen = have;
    return kIOReturnSuccess;
}

IOReturn RTLBluetoothFirmware::hciCmdSync(uint16_t opcode,
                                          const void *params, uint8_t paramLen,
                                          uint8_t *evtBuf, uint32_t evtCap,
                                          uint32_t *evtLen)
{
    IOReturn ret = hciCmd(opcode, params, paramLen);
    if (ret != kIOReturnSuccess)
        return ret;

    for (int attempt = 0; attempt < EVT_MAX_ATTEMPTS; attempt++) {
        uint32_t len = 0;
        ret = hciEvt(evtBuf, evtCap, &len);
        if (ret != kIOReturnSuccess)
            return ret;

        if (len < 3)
            continue;

        if (evtBuf[0] == HCI_EVT_COMMAND_STATUS && len >= 6) {
            uint16_t stOpcode = (uint16_t)(evtBuf[4] | (evtBuf[5] << 8));
            if (stOpcode == opcode) {
                if (evtBuf[2] != 0x00) {
                    IOLog(DRV ": opcode 0x%04X command-status 0x%02X\n",
                          opcode, evtBuf[2]);
                    return kIOReturnIOError;
                }
            }
            continue;
        }

        if (evtBuf[0] != HCI_EVT_COMMAND_COMPLETE || len < 6)
            continue;

        uint16_t rspOpcode = (uint16_t)(evtBuf[3] | (evtBuf[4] << 8));
        if (rspOpcode != opcode)
            continue;

        if (evtBuf[5] != 0x00) {
            IOLog(DRV ": opcode 0x%04X completed with status 0x%02X\n",
                  opcode, evtBuf[5]);
            return kIOReturnIOError;
        }
        *evtLen = len;
        return kIOReturnSuccess;
    }
    return kIOReturnTimeout;
}

IOReturn RTLBluetoothFirmware::readLocalVersion(RtlLocalVersion *out)
{
    uint8_t  evt[EVT_BUF_CAP] = {};
    uint32_t len = 0;

    IOReturn ret = hciCmdSync(HCI_OP_READ_LOCAL_VERSION, nullptr, 0,
                              evt, sizeof(evt), &len);
    if (ret != kIOReturnSuccess)
        return ret;

    if (len < 14)
        return kIOReturnUnderrun;

    out->hciVer       = evt[6];
    out->hciRev       = (uint16_t)(evt[7]  | (evt[8]  << 8));
    out->lmpVer       = evt[9];
    out->manufacturer = (uint16_t)(evt[10] | (evt[11] << 8));
    out->lmpSubver    = (uint16_t)(evt[12] | (evt[13] << 8));
    return kIOReturnSuccess;
}

IOReturn RTLBluetoothFirmware::rtlReadRomVersion(uint8_t *outVersion)
{
    uint8_t  evt[EVT_BUF_CAP] = {};
    uint32_t len = 0;

    IOReturn ret = hciCmdSync(RTL_OP_READ_ROM_VERSION, nullptr, 0,
                              evt, sizeof(evt), &len);
    if (ret != kIOReturnSuccess)
        return ret;

    if (len < 7)
        return kIOReturnUnderrun;

    *outVersion = evt[6];
    return kIOReturnSuccess;
}

// Epatch container (btrtl.c): patch for rom_version+1, stamped with fw version, config appended.
IOReturn RTLBluetoothFirmware::buildDownloadImage(uint8_t romVersion,
                                                  uint8_t **outBuf,
                                                  uint32_t *outLen)
{
    static const uint8_t extensionSig[RTL_EXT_SIG_LEN] = { 0x51, 0x04, 0xFD, 0x77 };

    const uint8_t  *fw    = kRtl8761buFw;
    const uint32_t  fwLen = kRtl8761buFwLen;

    if (fwLen < RTL_EPATCH_HEADER_LEN + RTL_EXT_SIG_LEN + 3)
        return kIOReturnBadArgument;

    if (memcmp(fw, "Realtech", 8) != 0) {
        IOLog(DRV ": bad epatch signature\n");
        return kIOReturnBadArgument;
    }
    if (memcmp(fw + fwLen - RTL_EXT_SIG_LEN, extensionSig, RTL_EXT_SIG_LEN) != 0) {
        IOLog(DRV ": extension section signature mismatch\n");
        return kIOReturnBadArgument;
    }

    int projectId = -1;
    const uint8_t *p = fw + fwLen - RTL_EXT_SIG_LEN;
    while (p >= fw + RTL_EPATCH_HEADER_LEN + 3) {
        uint8_t opcode = *--p;
        uint8_t length = *--p;
        uint8_t data   = *--p;

        if (opcode == 0xFF)
            break;
        if (length == 0) {
            IOLog(DRV ": zero-length instruction in extension section\n");
            return kIOReturnBadArgument;
        }
        if (opcode == 0x00 && length == 1) {
            projectId = data;
            break;
        }
        if (length > (uint8_t)(p - fw))
            return kIOReturnBadArgument;
        p -= length;
    }

    if (projectId != RTL8761B_PROJECT_ID) {
        IOLog(DRV ": firmware project id %d, expected %d (8761B)\n",
              projectId, RTL8761B_PROJECT_ID);
        return kIOReturnBadArgument;
    }

    uint32_t fwVersion  = OSReadLittleInt32(fw, 8);
    uint16_t numPatches = OSReadLittleInt16(fw, 12);

    if (fwLen < (uint32_t)(RTL_EPATCH_HEADER_LEN + RTL_EXT_SIG_LEN + 3) + 8u * numPatches)
        return kIOReturnBadArgument;

    const uint32_t chipIdBase = RTL_EPATCH_HEADER_LEN;
    const uint32_t lenBase    = chipIdBase + 2u * numPatches;
    const uint32_t offBase    = lenBase    + 2u * numPatches;

    uint16_t patchLen = 0;
    uint32_t patchOff = 0;
    for (uint16_t i = 0; i < numPatches; i++) {
        if (OSReadLittleInt16(fw, chipIdBase + 2u * i) == (uint16_t)(romVersion + 1)) {
            patchLen = OSReadLittleInt16(fw, lenBase + 2u * i);
            patchOff = OSReadLittleInt32(fw, offBase + 4u * i);
            break;
        }
    }

    if (patchOff == 0 || patchLen < 4 ||
        (uint64_t)patchOff + patchLen > fwLen) {
        IOLog(DRV ": no patch for chip id %u (rom_version 0x%02X)\n",
              romVersion + 1, romVersion);
        return kIOReturnBadArgument;
    }

    IOLog(DRV ": patch fw_version=0x%08X len=%u offset=0x%X\n",
          fwVersion, patchLen, patchOff);

    uint32_t total = (uint32_t)patchLen + kRtl8761buConfigLen;
    uint8_t *buf = (uint8_t *)IOMalloc(total);
    if (!buf)
        return kIOReturnNoMemory;

    memcpy(buf, fw + patchOff, patchLen - 4);
    OSWriteLittleInt32(buf, patchLen - 4, fwVersion);
    if (kRtl8761buConfigLen > 0)
        memcpy(buf + patchLen, kRtl8761buConfig, kRtl8761buConfigLen);

    *outBuf = buf;
    *outLen = total;
    return kIOReturnSuccess;
}

IOReturn RTLBluetoothFirmware::rtlDownload(const uint8_t *data, uint32_t len)
{
    // Final fragment carries the 0x80 end marker (may be empty).
    uint32_t fragNum  = len / RTL_FRAG_LEN + 1;
    uint32_t fragLen  = RTL_FRAG_LEN;
    uint8_t  j        = 0;
    uint8_t  cmd[1 + RTL_FRAG_LEN];
    uint8_t  evt[EVT_BUF_CAP];

    IOLog(DRV ": downloading %u bytes in %u fragments\n", len, fragNum);

    for (uint32_t i = 0; i < fragNum; i++) {
        uint8_t index = j++;
        if (index == 0x7F)      // index wraps to 1, not 0 (btrtl.c)
            j = 1;

        if (i == fragNum - 1) {
            index |= 0x80;      // data end marker
            fragLen = len % RTL_FRAG_LEN;
        }

        cmd[0] = index;
        if (fragLen > 0)
            memcpy(cmd + 1, data + (uint64_t)i * RTL_FRAG_LEN, fragLen);

        uint32_t evtLen = 0;
        IOReturn ret = kIOReturnTimeout;
        for (int attempt = 0; attempt < FRAG_MAX_ATTEMPTS; attempt++) {
            ret = hciCmdSync(RTL_OP_DOWNLOAD_FW, cmd,
                             (uint8_t)(fragLen + 1),
                             evt, sizeof(evt), &evtLen);
            if (ret == kIOReturnSuccess)
                break;
            if (ret != kIOReturnTimeout)
                break;
            IOLog(DRV ": fragment %u/%u timeout, retry %d\n",
                  i + 1, fragNum, attempt + 1);
            IOSleep(200);
        }
        if (ret != kIOReturnSuccess) {
            IOLog(DRV ": fragment %u/%u failed: 0x%08X\n", i + 1, fragNum, ret);
            return ret;
        }
        if (evtLen < 7) {
            IOLog(DRV ": fragment %u/%u short ack (%u bytes)\n",
                  i + 1, fragNum, evtLen);
            return kIOReturnUnderrun;
        }

        if ((i % 32) == 0)
            IOLog(DRV ": progress %u/%u fragments\n", i + 1, fragNum);
    }

    IOLog(DRV ": download complete\n");
    return kIOReturnSuccess;
}
