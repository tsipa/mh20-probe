// Probe update bundle storage (ProbeImageFormat.h) in a raw flash partition: streamed
// write from the web upload, validation, and a memory-mapped view for the OTA server.
// Portable template; the sketch passes an esp_partition adapter, the host test a model
// of NOR flash. Flash interface:
//   size_t size();                                        partition size
//   bool erase(uint32_t offset, uint32_t len);            4 KiB aligned
//   bool write(uint32_t offset, const uint8_t *d, size_t n);  into erased bytes only
//   const uint8_t *map();  void unmap();                  read view of the partition
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "ProbeImageFormat.h"
#include "StationLink.h"

// Request state of one probe bundle upload over the web page (ServiceWeb.h /probe-bundle):
// which callbacks may run, and what a failed upload reports. Only an upload that reached
// the store (begin(), which invalidates the stored bundle) may say the old bundle is gone;
// a request rejected before that leaves it unchanged.
struct BundleUpload {
  bool started = false;   // a file part arrived
  bool uploaded = false;  // the whole file was written
  bool failed = false;
  bool touched = false;   // the store's begin() ran: the stored bundle is no longer valid

  // File start. allowed: nothing else is uploading or restarting, the service network runs,
  // the name ends in .bin and the hooks exist. Returns true when the caller must now call
  // the store's begin() and pass its result to begun().
  bool start(bool allowed) {
    if (started) { failed = true; return false; }  // one file per request
    started = true; uploaded = false; failed = !allowed;
    touched = allowed;
    return allowed;
  }
  void begun(bool ok) { if (!ok) failed = true; }
  bool writing() const { return started && !failed; }  // pass the next chunk to the store
  void wrote(bool ok) { if (!ok) failed = true; }
  void ended(size_t totalBytes) { if (writing()) uploaded = totalBytes > 0; }
  // The client aborted. Returns true when the caller must abort the store.
  bool aborted() {
    const bool wasStarted = started;
    started = uploaded = false; failed = true;
    return wasStarted;
  }
  bool complete() const { return started && uploaded && !failed; }
  // Message for a request that did not end in a stored bundle.
  const char *failureText() const {
    return touched ? "Probe bundle upload failed. The previous bundle is no longer valid; upload again."
                   : "Upload rejected; the stored bundle is unchanged.";
  }
  void clear() { started = uploaded = failed = touched = false; }
};

template <class Flash>
class ProbeBundleStore {
 public:
  static constexpr uint32_t SECTOR = 4096;  // ESP32 flash erase unit
  constexpr explicit ProbeBundleStore(Flash &f) : flash(f) {}

  // Starts an upload. The caller must already have stopped every reader of the old
  // mapping (Link::clearBundle()). The first sector is erased at once, so an interrupted
  // upload never leaves the old bundle header in front of new data.
  bool begin() {
    flash.unmap();
    writing = false; written = 0; erasedTo = 0;
    if (flash.size() < PBUNDLE_MAX_SIZE || !eraseTo(1)) return false;
    writing = true;
    return true;
  }
  // Appends one chunk; sectors are erased just before they are first written.
  bool write(const uint8_t *d, size_t n) {
    if (!writing) return false;
    if (n > PBUNDLE_MAX_SIZE - written || !eraseTo(written + n) || !flash.write(uint32_t(written), d, n)) {
      writing = false;
      return false;
    }
    written += n;
    return true;
  }
  // Ends the upload and validates exactly the bytes received. Returns the mapped bundle,
  // or nullptr.
  const uint8_t *finish(pbundle_info_t &info) {
    const bool ok = writing && written > 0;
    writing = false;
    return ok ? load(info, written) : nullptr;
  }
  void abort() { writing = false; }
  // At boot: map and validate whatever the partition holds.
  const uint8_t *load(pbundle_info_t &info) { return load(info, flash.size()); }
  bool busy() const { return writing; }
  size_t bytes() const { return written; }

 private:
  Flash &flash;
  bool writing = false;
  size_t written = 0, erasedTo = 0;

  bool eraseTo(size_t end) {
    while (erasedTo < end) {
      if (erasedTo + SECTOR > flash.size() || !flash.erase(uint32_t(erasedTo), SECTOR)) return false;
      erasedTo += SECTOR;
    }
    return true;
  }
  const uint8_t *load(pbundle_info_t &info, size_t n) {
    const uint8_t *b = flash.map();
    return b && StationLink::validateBundle(b, n, info) ? b : nullptr;
  }
};
