#pragma once

#include <SdFat.h>
#include <stdint.h>

#include "usb_capture_protocol.h"

// SD card file listing and reads for the vendor USB interface (LIST_DIR,
// READ_FILE, CANCEL_FILE). Core0 only. SD access takes the MTP storage lock
// without waiting; a held lock answers BUSY or delays the next chunk.

// Register the SD card and the CSV log being written, which is flushed before
// it is listed or read so the host sees its current size.
void controllerUsbFilesBegin(SdFat& sd, FsFile& active_log);

// LIST_DIR: writes the reply payload (UsbCaptureDirListHeader and entries) to
// out. Returns a USB_CAPTURE_REPLY_* status.
int8_t controllerUsbFilesListDir(const uint8_t* body, uint16_t len,
                                 uint8_t* out, uint16_t out_cap, uint16_t& out_len);

// READ_FILE: opens the file and starts a transfer whose FILE_DATA records use
// seq. Ends any transfer already running. Returns a USB_CAPTURE_REPLY_* status.
int8_t controllerUsbFilesStartRead(uint16_t seq, const uint8_t* body, uint16_t len,
                                   UsbCaptureReadFileReply& reply);

// End the running transfer. A record the pump has already taken stays valid
// until controllerUsbFilesSent().
void controllerUsbFilesCancel();

// Drop the transfer and any staged record, including one being sent; for when
// the USB stream itself is reset.
void controllerUsbFilesReset();

// Read the next FILE_DATA record from SD when the stage buffer is free, and end
// a transfer the host has stopped reading. Call before taking __usb_mutex.
void controllerUsbFilesStage(uint32_t now_ms);

// Hand the staged record to the USB pump: returns its length (0 when none is
// ready) and keeps it valid until controllerUsbFilesSent().
uint32_t controllerUsbFilesTake(const uint8_t** record);
void controllerUsbFilesSent(uint32_t now_ms);
