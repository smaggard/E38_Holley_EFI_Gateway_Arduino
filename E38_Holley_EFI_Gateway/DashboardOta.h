#pragma once
#include <Preferences.h>
#include <Update.h>
#include <WebServer.h>
#include <esp_app_desc.h>
#include <esp_app_format.h>
#include <cstdlib>
#include <cstring>
#include "FirmwareVersion.h"

namespace DashboardOta
{
constexpr char FileSizeHeader[] = "X-Firmware-Size";
constexpr char SettingsHeader[] = "X-Gateway-Settings";
constexpr char Username[] = "admin";
constexpr char SettingsNamespace[] = "gateway-wifi";
constexpr char PasswordKey[] = "password";
constexpr size_t AppDescriptionOffset = sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t);
static_assert(AppDescriptionOffset == 32 && sizeof(esp_app_desc_t) == 256,
              "Update the firmware preview offsets for this ESP image format");

enum class UploadStage { Idle, Writing, Received, Failed };
UploadStage stage = UploadStage::Idle;
size_t fileSize = 0;
bool checkedImage = false;
bool rebootRequested = false;
const char *failure = nullptr;

const char Page[] PROGMEM = R"HTML(
<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Gateway firmware update</title>
<style>
:root{color-scheme:dark;font-family:system-ui,sans-serif;background:#10151d;color:#e7edf5}
body{max-width:720px;margin:auto;padding:28px 20px}a{color:#91c4ff}
h1{margin:14px 0 6px}p{color:#aebbc9;line-height:1.5}
.panel{background:#19222e;border:1px solid #303b49;border-radius:12px;padding:20px;margin-top:22px}
.versions{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin:0 0 20px}
dt,label{font-size:.85rem;font-weight:650;color:#aebbc9}dd{margin:5px 0 0;overflow-wrap:anywhere}
.version{display:block;font-size:1.25rem;font-weight:650}small{color:#aebbc9}
label,input,progress{display:block}input,progress{width:100%;margin-top:8px}
button{margin-top:16px;background:#97c8ff;color:#102031;border:0;border-radius:7px;
padding:10px 15px;font:inherit;font-weight:650;cursor:pointer}
button:disabled{opacity:.45;cursor:default}.error{color:#ff9d9d}.ok{color:#75ddba}
@media(max-width:420px){.versions{grid-template-columns:1fr}}
</style>
<main>
<a href="/">← Gateway dashboard</a>
<h1>Firmware update</h1>
<p>Upload the Arduino application .bin while the vehicle is parked or the gateway is on the bench.</p>
<div class="panel">
  <dl class="versions">
    <div><dt>Running version</dt><dd><span class="version">{{VERSION}}</span><small>{{BUILD}}</small></dd></div>
    <div><dt>Selected version</dt><dd><span class="version" id="version">—</span><small id="build"></small></dd></div>
  </dl>
  <form id="form">
    <label for="file">Application binary</label>
    <input id="file" type="file" accept=".bin,application/octet-stream" required>
    <button id="submit" type="submit" disabled>Upload and restart</button>
  </form>
  <progress id="progress" max="100" value="0" aria-label="Upload progress" hidden></progress>
  <p id="status" role="status">Choose the .ino.bin file exported by Arduino IDE.</p>
</div>
<noscript><p>Enable JavaScript to upload firmware.</p></noscript>
<section class="panel" aria-labelledby="bluetooth-heading">
  <h2 id="bluetooth-heading">Bluetooth pairing</h2>
  <p>Pairing PIN <strong>{{BLE_PIN}}</strong></p>
  <p>Enter this PIN when your iPhone prompts you to pair with E38 Holley Gateway.</p>
</section>
<section class="panel" aria-labelledby="password-heading">
  <h2 id="password-heading">Dashboard password</h2>
  <p>This password also secures the gateway’s Wi-Fi. Changing it restarts the gateway.</p>
  <form id="password-form">
    <label for="new-password">New password</label>
    <input id="new-password" type="password" minlength="8" maxlength="63" required autocomplete="new-password">
    <label for="confirm-password" style="margin-top:12px">Confirm new password</label>
    <input id="confirm-password" type="password" minlength="8" maxlength="63" required autocomplete="new-password">
    <button id="save-password" type="submit">Change password and restart</button>
  </form>
  <p id="password-status" role="status">Use 8–63 printable characters.</p>
</section>
</main>
<script>
const fileInput=document.getElementById('file'), submit=document.getElementById('submit');
const version=document.getElementById('version'), build=document.getElementById('build');
const status=document.getElementById('status'), progress=document.getElementById('progress');
let selected=null;
function showStatus(message, kind='') {
  status.textContent=message;
  status.className=kind;
}
function readText(bytes, offset, length) {
  const field=bytes.subarray(offset, offset+length);
  const terminator=field.indexOf(0);
  return new TextDecoder().decode(terminator < 0 ? field : field.subarray(0, terminator));
}
fileInput.addEventListener('change', async () => {
  const file=fileInput.files[0];
  selected=null; submit.disabled=true; progress.hidden=true; version.textContent='—'; build.textContent='';
  if (!file) {
    showStatus('Choose the .ino.bin file exported by Arduino IDE.');
    return;
  }
  showStatus('Reading firmware version…');
  try {
    const data=new DataView(await file.slice(0,352).arrayBuffer());
    if (fileInput.files[0] !== file) return;
    if (!/\.bin$/i.test(file.name) || data.byteLength < 36 || data.getUint8(0)!==0xe9 ||
        data.getUint16(12,true)!==9 || data.getUint32(32,true)!==0xabcd5432) {
      throw new Error('Choose an ESP32-S3 application .ino.bin file, such as the Arduino export.');
    }
    const bytes=new Uint8Array(data.buffer);
    if (bytes.length >= 352 && readText(bytes,288,16)==='E38HOLLEY-FW-V1') {
      version.textContent=readText(bytes,304,24);
      build.textContent=readText(bytes,328,24);
    } else {
      version.textContent='Unversioned';
    }
    selected=file; submit.disabled=false;
    showStatus(file.name+' · '+Math.ceil(file.size/1024)+' KiB');
  } catch (error) {
    if (fileInput.files[0] === file) showStatus(error.message,'error');
  }
});
document.getElementById('form').addEventListener('submit', event => {
  event.preventDefault();
  if (!selected) return;
  submit.disabled=true; fileInput.disabled=true; progress.hidden=false; progress.value=0;
  showStatus('Uploading firmware. Keep power connected.');
  const request=new XMLHttpRequest();
  request.open('POST','/update');
  request.setRequestHeader('X-Firmware-Size',String(selected.size));
  request.upload.onprogress=event => {
    if (event.lengthComputable) progress.value=event.loaded/event.total*100;
  };
  function failed(message) {
    showStatus(message,'error'); submit.disabled=false; fileInput.disabled=false;
  }
  request.onload=() => {
    if (request.status===200) {
      progress.value=100;
      showStatus('Firmware accepted. The gateway is restarting. Reconnect to its Wi-Fi, then reload this page to verify the running version.','ok');
    } else {
      failed(request.responseText || 'Firmware upload failed (HTTP '+request.status+').');
    }
  };
  request.onerror=() => failed('Connection lost. Reconnect and check the running version before retrying.');
  request.onabort=() => failed('Upload canceled.');
  const form=new FormData();
  form.append('firmware',selected);
  request.send(form);
});
document.getElementById('password-form').addEventListener('submit', async event => {
  event.preventDefault();
  const entry=document.getElementById('new-password');
  const confirmation=document.getElementById('confirm-password');
  const button=document.getElementById('save-password');
  const message=document.getElementById('password-status');
  message.className='error';
  if (!/^[ -~]{8,63}$/.test(entry.value)) {
    message.textContent='Use 8–63 printable ASCII characters.';
    return;
  }
  if (entry.value !== confirmation.value) {
    message.textContent='The passwords do not match.';
    return;
  }
  button.disabled=true;
  message.className='';
  message.textContent='Saving password…';
  try {
    const response=await fetch('/update/password',{
      method:'POST',
      headers:{'X-Gateway-Settings':'1'},
      body:new URLSearchParams({password:entry.value})
    });
    const result=await response.text();
    if (!response.ok) throw new Error(result || 'Password change failed.');
    entry.value=''; confirmation.value='';
    message.className='ok';
    message.textContent='Password saved. Reconnect to the gateway’s Wi-Fi and sign in again with the new password.';
  } catch (error) {
    message.className='error';
    message.textContent=error.message;
    button.disabled=false;
  }
});
</script>
</html>
)HTML";

bool validPassword(const String &password)
{
  if (password.length() < 8 || password.length() > 63)
    return false;
  for (size_t i = 0; i < password.length(); ++i)
    if (password[i] < ' ' || password[i] > '~')
      return false;
  return true;
}

String loadPassword(const char *fallback)
{
  Preferences settings;
  if (!settings.begin(SettingsNamespace, true))
    return fallback;
  const String saved = settings.getString(PasswordKey, "");
  settings.end();
  return validPassword(saved) ? saved : String(fallback);
}

bool savePassword(const String &password)
{
  Preferences settings;
  if (!settings.begin(SettingsNamespace, false))
    return false;
  const size_t saved = settings.putString(PasswordKey, password);
  settings.end();
  return saved == password.length();
}

void resetUpload()
{
  if (Update.isRunning())
    Update.abort();
  stage = UploadStage::Idle;
  fileSize = 0;
  checkedImage = false;
  failure = nullptr;
}

void failUpload(const char *message)
{
  resetUpload();
  stage = UploadStage::Failed;
  failure = message;
}

bool validAppHeader(const uint8_t *bytes, size_t count)
{
  if (count < AppDescriptionOffset + sizeof(uint32_t))
    return false;
  esp_image_header_t header;
  uint32_t descriptionMagic;
  memcpy(&header, bytes, sizeof(header));
  memcpy(&descriptionMagic, bytes + AppDescriptionOffset, sizeof(descriptionMagic));
  return header.magic == ESP_IMAGE_HEADER_MAGIC && header.chip_id == ESP_CHIP_ID_ESP32S3 &&
         descriptionMagic == ESP_APP_DESC_MAGIC_WORD;
}

void receiveUpload(WebServer &server, const char *password)
{
  HTTPUpload &upload = server.upload();
  switch (upload.status)
  {
    case UPLOAD_FILE_START:
    {
      // The form parser calls this before the POST handler. Authenticate before any flash operation.
      if (!server.authenticate(Username, password))
        return;
      if (stage != UploadStage::Idle || upload.name != "firmware")
      {
        failUpload("Upload one application binary.");
        return;
      }
      // A custom header requires a same-origin request or CORS permission.
      const String sizeHeader = server.header(FileSizeHeader);
      const char *start = sizeHeader.c_str();
      char *end = nullptr;
      const unsigned long size = strtoul(start, &end, 10);
      if (*start < '0' || *start > '9' || *end != '\0' || size == 0 || size >= UPDATE_SIZE_UNKNOWN)
      {
        failUpload("Select a firmware binary on the update page.");
        return;
      }
      if (!Update.begin(size, U_FLASH))
      {
        failUpload("Unable to start OTA. Check the partition scheme and firmware size.");
        return;
      }
      fileSize = size;
      stage = UploadStage::Writing;
      break;
    }
    case UPLOAD_FILE_WRITE:
      if (stage != UploadStage::Writing || upload.currentSize == 0)
        return;
      if (!checkedImage && !validAppHeader(upload.buf, upload.currentSize))
      {
        failUpload("Use the ESP32-S3 application .ino.bin file.");
        return;
      }
      checkedImage = true;
      if (Update.write(upload.buf, upload.currentSize) != upload.currentSize)
        failUpload("Flash write failed or the upload was larger than expected.");
      break;
    case UPLOAD_FILE_END:
      if (stage != UploadStage::Writing)
        return;
      if (checkedImage && upload.totalSize == fileSize)
        stage = UploadStage::Received;
      else
        failUpload("The firmware upload was incomplete.");
      break;
    case UPLOAD_FILE_ABORTED:
      resetUpload();
      break;
  }
}

void begin(WebServer &server, const char *password, uint32_t (*bluetoothPairingCode)())
{
  const char *headers[] = {FileSizeHeader, SettingsHeader};
  server.collectHeaders(headers, sizeof(headers) / sizeof(headers[0]));
  server.on("/update", HTTP_GET, [&server, password, bluetoothPairingCode]() {
    server.sendHeader("Cache-Control", "no-store");
    if (!server.authenticate(Username, password))
    {
      server.requestAuthentication(BASIC_AUTH, "Gateway firmware update");
      return;
    }
    server.sendHeader("X-Frame-Options", "DENY");
    String page(FPSTR(Page));
    page.replace("{{VERSION}}", GatewayFirmware::Info.version);
    page.replace("{{BUILD}}", GatewayFirmware::Info.build);
    const uint32_t pin = bluetoothPairingCode();
    page.replace("{{BLE_PIN}}", pin ? String(pin) : String("Unavailable"));
    server.send(200, "text/html", page);
  });
  server.on("/update", HTTP_POST, [&server, password]() {
    if (!server.authenticate(Username, password))
    {
      resetUpload();
      server.requestAuthentication(BASIC_AUTH, "Gateway firmware update");
      return;
    }
    if (stage != UploadStage::Received || !Update.end())
    {
      const char *message = failure ? failure : "Firmware was missing or failed validation.";
      resetUpload();
      server.send(400, "text/plain", message);
      return;
    }
    resetUpload();
    server.send(200, "text/plain", "Firmware accepted. Restarting.");
    rebootRequested = true;
  }, [&server, password]() {
    receiveUpload(server, password);
  });
  server.on("/update/password", HTTP_POST, [&server, password]() {
    server.sendHeader("Cache-Control", "no-store");
    if (!server.authenticate(Username, password))
    {
      server.requestAuthentication(BASIC_AUTH, "Gateway firmware update");
      return;
    }
    if (server.header(SettingsHeader) != "1")
    {
      server.send(400, "text/plain", "Use the password form on the update page.");
      return;
    }
    const String newPassword = server.arg("password");
    if (!validPassword(newPassword))
    {
      server.send(400, "text/plain", "Use 8–63 printable ASCII characters.");
      return;
    }
    if (!savePassword(newPassword))
    {
      server.send(500, "text/plain", "Could not save the password.");
      return;
    }
    server.send(200, "text/plain", "Password saved. Restarting.");
    rebootRequested = true;
  });
}
} // namespace DashboardOta
