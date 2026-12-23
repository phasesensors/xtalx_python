# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Telling XtalX's USB devices apart, and claiming one.
'''
import usb.util


# The USB device class that says only "vendor-specific": every XtalX product
# has it.
USB_VENDOR_SPECIFIC_CLASS = 0xFF

# All XtalX products share one USB vendor and product ID, so usb_kind()
# tells them apart; see there.
XTALX_USB_IDS      = {'idVendor': 0x0483, 'idProduct': 0xA34E}
SHARED_SUBCLASS    = 0x00
XTI_SUBCLASS       = 0x0E
XTIHR_SUBCLASS     = 0x13
SPIA_SUBCLASS      = 0x0D
MBA_SUBCLASS       = 0x0C
XTI_PRODUCT        = 'XtalX'

# What a USB device is.  The model gives XTIs and XTIHRs the same kind of
# entry, so that an XTI whose firmware is changed from one to the other
# keeps its entry.
USB_XTI   = 'xti'
USB_XTIHR = 'xtihr'
USB_SPIA  = 'spia'
USB_MBA   = 'mba'


def usb_kind(dev):
    '''
    Returns USB_XTI, USB_XTIHR, USB_SPIA or USB_MBA if dev, a USB device
    with the XtalX vendor and product ID, is an XTI, an XTIHR, a SPIA or an
    MBA, else None.
    All XtalX devices are vendor-specific (class 0xFF).  Newer firmware
    gives each product its own device sub-class (0x0E for XTIs, 0x13 for
    XTIHRs, 0x0D for SPIAs, 0x0C for MBAs), so no string needs reading.
    Firmware from before that, for several products, shares sub-class 0x00,
    where only the product string ("XtalX" for an XTI) tells them apart;
    reading it costs USB traffic, so it is read only then.  That includes
    1.0.9, the standard XTI firmware.
    '''
    if dev.bDeviceClass != USB_VENDOR_SPECIFIC_CLASS:
        return None
    if dev.bDeviceSubClass == XTI_SUBCLASS:
        return USB_XTI
    if dev.bDeviceSubClass == XTIHR_SUBCLASS:
        return USB_XTIHR
    if dev.bDeviceSubClass == SPIA_SUBCLASS:
        return USB_SPIA
    if dev.bDeviceSubClass == MBA_SUBCLASS:
        return USB_MBA
    if dev.bDeviceSubClass == SHARED_SUBCLASS:
        return USB_XTI if dev.product == XTI_PRODUCT else None
    return None


def claim_interfaces(dev):
    '''
    Claims every interface of dev's active configuration, so that this
    program has the device to itself.  Raises a USBError (access denied)
    if another program has already claimed one.
    '''
    for intf in dev.get_active_configuration():
        usb.util.claim_interface(dev, intf.bInterfaceNumber)
