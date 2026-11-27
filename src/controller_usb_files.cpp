#include "controller_usb_files.h"

#include <Arduino.h>

#include <string.h>

#include "Configuration.h"
#include "controller_mtp_storage.h"

namespace {

static_assert(USB_CAPTURE_FILE_CHUNK_BYTES > 0 &&
                  sizeof(UsbCaptureRecordHeader) + sizeof(UsbCaptureFileDataHeader) +
                          USB_CAPTURE_FILE_CHUNK_BYTES <= UINT16_MAX,
              "FILE_DATA records must fit the 16-bit record length");

// Long names are at most 255 bytes.
constexpr size_t MAX_NAME_BYTES = 255;
static_assert(USB_CAPTURE_DIR_PAGE_BYTES >=
                  sizeof(UsbCaptureDirListHeader) + sizeof(UsbCaptureDirEntry) + MAX_NAME_BYTES,
              "A LIST_DIR page must hold the longest entry");

constexpr uint16_t STAGE_DATA_OFFSET =
    sizeof(UsbCaptureRecordHeader) + sizeof(UsbCaptureFileDataHeader);

SdFat* files_sd = nullptr;
FsFile* files_active_log = nullptr;

FsFile read_file;
bool read_active = false;
uint16_t read_seq = 0;
uint64_t read_offset = 0;
uint64_t read_remaining = 0;
uint32_t last_progress_ms = 0;

uint8_t stage[STAGE_DATA_OFFSET + USB_CAPTURE_FILE_CHUNK_BYTES] __attribute__((aligned(4)));
uint32_t stage_len = 0;
bool stage_taken = false;

class SdTryLock {
 public:
  SdTryLock() : locked_(controllerMtpStorageTryLock()) {}
  ~SdTryLock() {
    if (locked_) {
      controllerMtpStorageUnlock();
    }
  }
  bool locked() const { return locked_; }

 private:
  bool locked_;
};

bool parsePath(const uint8_t* data, uint16_t len, char* out) {
  if (len == 0) {
    strcpy(out, "/");
    return true;
  }
  if (len > USB_CAPTURE_MAX_PATH_BYTES || data[0] != '/' || memchr(data, '\0', len) != nullptr) {
    return false;
  }
  memcpy(out, data, len);
  out[len] = '\0';
  return true;
}

void flushActiveLog() {
  if (files_active_log != nullptr && *files_active_log) {
    files_active_log->flush();
  }
}

int8_t storageStatus() {
  if (files_sd == nullptr || !controllerMtpStorageReady()) {
    return USB_CAPTURE_REPLY_NO_STORAGE;
  }
  return USB_CAPTURE_REPLY_OK;
}

void endRead() {
  if (read_file) {
    read_file.close();
  }
  read_active = false;
}

}  // namespace

void controllerUsbFilesBegin(SdFat& sd, FsFile& active_log) {
  files_sd = &sd;
  files_active_log = &active_log;
}

int8_t controllerUsbFilesListDir(const uint8_t* body, uint16_t len,
                                 uint8_t* out, uint16_t out_cap, uint16_t& out_len) {
  out_len = 0;
  UsbCaptureListDirCommand cmd = {};
  char path[USB_CAPTURE_MAX_PATH_BYTES + 1];
  if (len < sizeof(cmd) || out_cap < USB_CAPTURE_DIR_PAGE_BYTES ||
      !parsePath(body + sizeof(cmd), static_cast<uint16_t>(len - sizeof(cmd)), path)) {
    return USB_CAPTURE_REPLY_INVALID;
  }
  memcpy(&cmd, body, sizeof(cmd));
  const int8_t storage = storageStatus();
  if (storage != USB_CAPTURE_REPLY_OK) {
    return storage;
  }
  SdTryLock lock;
  if (!lock.locked()) {
    return USB_CAPTURE_REPLY_BUSY;
  }
  flushActiveLog();

  FsFile dir = files_sd->open(path, O_RDONLY);
  if (!dir) {
    return USB_CAPTURE_REPLY_NOT_FOUND;
  }
  if (!dir.isDir() || (cmd.cookie != 0 && !dir.seekSet(cmd.cookie))) {
    dir.close();
    return USB_CAPTURE_REPLY_INVALID;
  }

  UsbCaptureDirListHeader header = {};
  uint16_t pos = sizeof(header);
  FsFile entry;
  char name[MAX_NAME_BYTES + 1];
  while (true) {
    // The cookie is the directory position before the entry that did not fit.
    const uint32_t before = static_cast<uint32_t>(dir.curPosition());
    if (!entry.openNext(&dir, O_RDONLY)) {
      header.flags |= USB_CAPTURE_DIR_END;
      break;
    }
    const size_t name_len = entry.getName(name, sizeof(name));
    if (name_len == 0 || strcmp(name, ".") == 0 || strcmp(name, "..") == 0) {
      entry.close();
      continue;
    }
    const uint16_t need = static_cast<uint16_t>(sizeof(UsbCaptureDirEntry) + name_len);
    if (pos + need > USB_CAPTURE_DIR_PAGE_BYTES) {
      entry.close();
      header.next_cookie = before;
      break;
    }
    UsbCaptureDirEntry info = {};
    info.size = entry.isDir() ? 0 : entry.fileSize();
    if (!entry.getModifyDateTime(&info.fat_date, &info.fat_time)) {
      info.fat_date = 0;
      info.fat_time = 0;
    }
    info.flags = (entry.isDir() ? USB_CAPTURE_ENTRY_DIR : 0) |
                 (entry.isHidden() ? USB_CAPTURE_ENTRY_HIDDEN : 0);
    info.name_len = static_cast<uint8_t>(name_len);
    entry.close();
    memcpy(out + pos, &info, sizeof(info));
    memcpy(out + pos + sizeof(info), name, name_len);
    pos = static_cast<uint16_t>(pos + need);
    header.count++;
  }
  dir.close();
  memcpy(out, &header, sizeof(header));
  out_len = pos;
  return USB_CAPTURE_REPLY_OK;
}

int8_t controllerUsbFilesStartRead(uint16_t seq, const uint8_t* body, uint16_t len,
                                   UsbCaptureReadFileReply& reply) {
  controllerUsbFilesCancel();
  reply = {};
  UsbCaptureReadFileCommand cmd = {};
  char path[USB_CAPTURE_MAX_PATH_BYTES + 1];
  if (len < sizeof(cmd) ||
      !parsePath(body + sizeof(cmd), static_cast<uint16_t>(len - sizeof(cmd)), path)) {
    return USB_CAPTURE_REPLY_INVALID;
  }
  memcpy(&cmd, body, sizeof(cmd));
  const int8_t storage = storageStatus();
  if (storage != USB_CAPTURE_REPLY_OK) {
    return storage;
  }
  SdTryLock lock;
  if (!lock.locked()) {
    return USB_CAPTURE_REPLY_BUSY;
  }
  flushActiveLog();

  read_file = files_sd->open(path, O_RDONLY);
  if (!read_file) {
    return USB_CAPTURE_REPLY_NOT_FOUND;
  }
  const uint64_t size = read_file.fileSize();
  if (read_file.isDir() || cmd.offset > size) {
    read_file.close();
    return USB_CAPTURE_REPLY_INVALID;
  }
  if (cmd.offset != 0 && !read_file.seekSet(cmd.offset)) {
    read_file.close();
    return USB_CAPTURE_REPLY_IO_ERROR;
  }
  uint64_t length = size - cmd.offset;
  if (cmd.length != 0 && cmd.length < length) {
    length = cmd.length;
  }
  reply.file_size = size;
  reply.length = length;
  if (!read_file.getModifyDateTime(&reply.fat_date, &reply.fat_time)) {
    reply.fat_date = 0;
    reply.fat_time = 0;
  }

  read_active = true;
  read_seq = seq;
  read_offset = cmd.offset;
  read_remaining = length;
  last_progress_ms = millis();
  return USB_CAPTURE_REPLY_OK;
}

void controllerUsbFilesCancel() {
  endRead();
  if (!stage_taken) {
    stage_len = 0;
  }
}

void controllerUsbFilesReset() {
  endRead();
  stage_len = 0;
  stage_taken = false;
}

void controllerUsbFilesStage(uint32_t now_ms) {
  if (!read_active) {
    return;
  }
  if ((int32_t)(now_ms - last_progress_ms) > (int32_t)USB_CAPTURE_KEEPALIVE_TIMEOUT_MS) {
    // The host stopped reading; don't hold the file open for it.
    controllerUsbFilesCancel();
    return;
  }
  if (stage_len != 0) {
    return;
  }
  SdTryLock lock;
  if (!lock.locked()) {
    return;
  }

  UsbCaptureFileDataHeader data = {};
  data.offset = read_offset;
  uint32_t n = read_remaining < USB_CAPTURE_FILE_CHUNK_BYTES
      ? static_cast<uint32_t>(read_remaining)
      : USB_CAPTURE_FILE_CHUNK_BYTES;
  if (n > 0 && read_file.read(stage + STAGE_DATA_OFFSET, n) != static_cast<int>(n)) {
    n = 0;
    data.flags = USB_CAPTURE_FILE_LAST | USB_CAPTURE_FILE_ERROR;
  } else {
    read_offset += n;
    read_remaining -= n;
    if (read_remaining == 0) {
      data.flags = USB_CAPTURE_FILE_LAST;
    }
  }
  if (data.flags & USB_CAPTURE_FILE_LAST) {
    endRead();
  }

  UsbCaptureRecordHeader hdr = {};
  const uint16_t length = static_cast<uint16_t>(STAGE_DATA_OFFSET + n);
  usbCaptureFillHeader(hdr, USB_CAPTURE_REC_FILE_DATA, length, read_seq);
  memcpy(stage, &hdr, sizeof(hdr));
  memcpy(stage + sizeof(hdr), &data, sizeof(data));
  stage_len = length;
  stage_taken = false;
}

uint32_t controllerUsbFilesTake(const uint8_t** record) {
  if (stage_len == 0 || stage_taken) {
    return 0;
  }
  stage_taken = true;
  *record = stage;
  return stage_len;
}

void controllerUsbFilesSent(uint32_t now_ms) {
  stage_len = 0;
  stage_taken = false;
  last_progress_ms = now_ms;
}
