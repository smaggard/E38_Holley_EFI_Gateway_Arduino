#pragma once
#include <WiFi.h>
#include <WebServer.h>
#include "DashboardOta.h"

// Connect directly from a phone or laptop. Change these before uploading.
constexpr char DashboardSsid[] = "E38-Holley-Gateway";
constexpr char DashboardPassword[] = "E38_H0ll3Y"; // Factory default for unconfigured devices.

struct ParameterReading
{
  float value = 0;
  uint32_t updated = 0;
  uint32_t count = 0;
  int result = 0;
  byte length = 0;
  byte data[8]{};
};

// These indices also match the order of labels in the embedded page.
enum DashboardPowerReading
{
  DashboardChargeTemperature = 9,
  DashboardAirflow,
  DashboardEstimatedTorque,
  DashboardEstimatedPower,
  DashboardRpm,
  DashboardAfr,
  DashboardFuelFlow,
  DashboardMap,
  DashboardBaro,
  DashboardEthanol,
  DashboardConverterSlip,
  DashboardConverterPressure,
  DashboardTransmissionTemperature,
  DashboardInputShaftSpeed,
  DashboardLeftFrontSpeed,
  DashboardRightFrontSpeed,
  DashboardLeftRearSpeed,
  DashboardRightRearSpeed,
  DashboardRearWheelSlip,
  DashboardInstantMpg,
  DashboardRollingMpg,
  DashboardRollingMpgOutput,
  DashboardDistanceToEmpty,
  DashboardReadingCount
};

enum DashboardSampleResult
{
  DashboardSampleOk,
  DashboardBadLength,
  DashboardBadStatus,
  DashboardBadValue,
  DashboardNoSamples
};

enum class PowerPublicationState : byte
{
  Waiting, Rpm, Afr, FuelFlow, Map, Baro, Ethanol, ZeroInput, InvalidEstimate, Sending
};
constexpr unsigned PowerInputCount = static_cast<unsigned>(PowerPublicationState::ZeroInput) - 1;

struct RollingMpgStatus
{
  double miles = 0;
  double gallons = 0;
  uint32_t saves = 0;
  bool saved = false;
  bool restored = false;
};

// The CAN loop writes readings. The HTTP task serves a snapshot under dashboardLock.
struct DashboardState
{
  ParameterReading readings[DashboardReadingCount];
  bool ready = false;
  PowerPublicationState powerPublication = PowerPublicationState::Waiting;
  uint32_t powerStaleEvents[PowerInputCount] = {};
  RollingMpgStatus rollingMpg;
  uint32_t can2Ok = 0;
  uint32_t can2Pending = 0;
  uint32_t can2NoBuffer = 0;
  uint32_t can2Other = 0;
  uint32_t can2Rx0Overflows = 0;
  uint32_t can2Rx1Overflows = 0;
  uint32_t can1Failures = 0;
  uint32_t can1Missed = 0;
  byte tec = 0;
  byte errors = 0;
};

DashboardState dashboard;
portMUX_TYPE dashboardLock = portMUX_INITIALIZER_UNLOCKED;
WebServer dashboardServer(80);

void recordParameter(unsigned index, float value, const byte *data,
                     byte length, int result)
{
  length = length <= 8 ? length : 8;
  const uint32_t now = millis();
  portENTER_CRITICAL(&dashboardLock);
  ParameterReading &reading = dashboard.readings[index];
  reading.value = value;
  reading.updated = now;
  ++reading.count;
  reading.result = result;
  reading.length = length;
  if (length)
    memcpy(reading.data, data, length);
  portEXIT_CRITICAL(&dashboardLock);
}

const char DashboardPage[] PROGMEM = R"HTML(
<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>E38 / Holley CAN gateway</title>
<style>
:root{color-scheme:dark;font-family:system-ui,sans-serif;background:#10151d;color:#e7edf5}
body{max-width:1200px;margin:auto;padding:24px}h1{font-size:28px;margin-bottom:8px}
h2{font-size:20px;margin-top:32px}p{color:#aebbc9;line-height:1.5}
.scroll{overflow:auto;background:#19222e;border-radius:12px}
table{border-collapse:collapse;width:100%;white-space:nowrap}
th,td{text-align:left;padding:13px;border-bottom:1px solid #303b49}
th{color:#aebbc9;font-size:13px}td code{font-size:12px}.fresh{color:#75ddba}
.stale{color:#ffc47a}#connection{font-weight:600}#stats{font-family:monospace}
</style>
<h1>E38 / Holley CAN gateway</h1>
<p><a href="/update" style="color:#91c4ff">Firmware update</a></p>
<p id="connection">Connecting...</p>
<h2>GM CAN1 to Holley CAN2</h2>
<div class="scroll"><table><thead><tr><th>Parameter</th><th>Value</th><th>CAN IDs</th>
<th>Outgoing bytes</th><th>Age</th><th>Attempts</th><th>Latest TX result</th></tr></thead>
<tbody id="gm"></tbody></table></div>
<h2>Holley CAN2 to GM CAN1</h2>
<div class="scroll"><table><thead><tr><th>Parameter</th><th>Value</th><th>CAN IDs</th>
<th>Bytes</th><th>Age</th><th>Updates</th><th>Latest result</th></tr></thead>
<tbody id="holley"></tbody></table></div>
<h2>Holley engine estimates</h2>
<p id="powerPublication">Waiting for publisher status…</p>
<p id="powerStaleEvents"></p>
<div class="scroll"><table><thead><tr><th>Parameter</th><th>Value</th><th>CAN IDs</th>
<th>Bytes</th><th>Age</th><th>Updates</th><th>Latest result</th></tr></thead>
<tbody id="estimates"></tbody></table></div>
<h2>Fuel economy</h2>
<div class="scroll"><table><thead><tr><th>Parameter</th><th>Value</th><th>CAN ID group</th>
<th>Bytes</th><th>Age</th><th>Updates</th><th>Status</th></tr></thead>
<tbody id="fuelEconomy"></tbody></table></div>
<p>The rolling average starts after 5 miles and uses up to the latest 300 miles of front-wheel distance
and fuel used, including fuel at idle. The gateway saves new data about once a minute and restores it at startup.</p>
<p>Distance to empty uses the GM fuel level, a 26-gallon tank, and rolling MPG. It leaves a 20-mile reserve.</p>
<h2>Holley telemetry inputs</h2>
<div class="scroll"><table><thead><tr><th>Parameter</th><th>Value</th><th>CAN ID group</th>
<th>Received bytes</th><th>Age</th><th>Frames</th><th>Input status</th></tr></thead>
<tbody id="estimateInputs"></tbody></table></div>
<p>Stale events count once each time a valid required sample ages past 500 ms.
AFR and fuel blend are optional during fuel cut.
Converter slip and apply pressure are used for GM transmission status.</p>
<p>Age measures the latest received input or transmit attempt. Amber marks values older than
3 seconds. This dashboard timeout is independent of the Holley NODATA timeout.
CAN2 pending means the library stopped waiting while the frame was still pending.
CAN1 queued means TWAI accepted the frame into its transmit queue.</p>
<h2>CAN status</h2><p id="stats">Waiting for status...</p>
<p>CAN2 receive overflow counts report observed buffer flags since boot.
Multiple dropped frames can set the same flag between polls.</p>
<script>
// Keep row order aligned with the firmware's dashboard indices.
const labels=[
 ['Fuel level','%','0x4D1 → 0x1E202001'],
 ['Reduced power','','0x4D1 → 0x1E20E001'],
 ['A/C request','','0x3D1 → 0x1E206001'],
 ['A/C high-side pressure','psi','0x3F9 → 0x1E20A001'],
 ['Outside air','°F','0x3F1 → 0x1E212001'],
 ['Steering wheel angle','°','0x1E5 → 0x1E216001'],
 ['Park input','','0x1E52D000 / mask 0x1FFFF800'],
 ['Gear input','','0x1E4FD000 / mask 0x1FFFF800'],
 ['GM gear output','','0x1F5'],
 ['Post-rotor MAT','°F','0x1E079000'],
 ['Estimated airflow','lb/min',''],
 ['Estimated crank torque','lb-ft','0x1E21A001'],
 ['Estimated crank horsepower','hp','0x1E21E001'],
 ['Engine RPM','rpm','0x1E005000'],
 ['Average AFR','','0x1E021000'],
 ['Fuel flow','lb/hr','0x1E045000'],
 ['MAP','kPa','0x1E071000'],
 ['Barometric pressure','kPa','0x1E081000'],
 ['Flex Fuel (ECU Input #2)','%','0x1E4AD000'],
 ['Converter slip (ECU Input #28)','%','0x1E515000'],
 ['Converter apply pressure (ECU Input #31)','%','0x1E521000'],
 ['Transmission oil temperature (ECU Input #21)','°C','0x1E4F9000 → 0x4C9'],
 ['Input shaft speed (ECU Input #30)','rpm','0x1E51D000'],
 ['Left front wheel','mph','0x0C5 → 0x1E202002'],
 ['Right front wheel','mph','0x0C5 → 0x1E206002'],
 ['Left rear wheel','mph','0x0C1 → 0x1E20A002'],
 ['Right rear wheel','mph','0x0C1 → 0x1E20E002'],
 ['Rear wheel slip','%','0x1E212002'],
 ['Instant MPG','mpg','0x1E041000'],
 ['Rolling 300-mile MPG','mpg',''],
 ['Rolling MPG sent to Holley','mpg','0x1E216002'],
 ['Distance to empty (20 mi reserve)','mi','0x1E21A002']];
function row(r,i){
 const [label,unit,ids]=labels[i],seen=r.count>0;
 let value=seen?r.value.toFixed(2)+' '+unit:'Waiting';
 if(seen&&[1,2,6].includes(i))value=r.value?'On':'Off';
 if(seen&&i===8)value=r.value===0?(r.data[0]===15?'Park':'Neutral'):r.value===-1?'Reverse':'Gear '+r.value;
 const bytes=seen?r.data.map(b=>b.toString(16).padStart(2,'0').toUpperCase()).join(' '):'—';
 let result='Received';
 if(i===10)result='Calculated';
 if(i<6||i===11||i===12||(i>=23&&i<28)||i>=30)result=r.result===0?'Completed':r.result===7?'Pending at timeout':r.result===6?'No TX buffer':'Error '+r.result;
 if(i===8)result=r.result===0?'Queued':'Queue error '+r.result;
 const telemetry=i===9||(i>=13&&i<23)||i===28;
 const freshnessLimit=i===21?1500:i===28?1000:i>=29?3000:i>=13?500:3000;
 if(telemetry){
  if(r.result!==0)value='—';
  if(r.result===1)result='Unexpected frame length';
  else if(r.result===2)result='Rejected status '+r.data[7];
  else if(r.result===3)result='Invalid value';
  else if(i>=13&&r.age>freshnessLimit)result='Stale';
  else if([13,15,16,17].includes(i)&&r.value===0)result='Waiting for nonzero value';
  else result=r.data.length===8?'Valid (status '+r.data[7]+')':'Valid';
 }
 if(i===28&&r.age>freshnessLimit)value='—';
 if(i===31&&seen&&r.age>freshnessLimit){
  value='—';
  result='Waiting for fuel level and rolling MPG';
 }
 if(i===29){
  result=r.result===0?'Calculated':'Waiting for 5 miles and fuel use';
  if(r.result!==0)value='—';
 }
 return '<tr><td>'+label+'</td><td>'+value+'</td><td><code>'+ids+'</code></td><td><code>'+bytes+
 '</code></td><td class="'+(r.age>freshnessLimit?'stale':'fresh')+'">'+(seen?(r.age/1000).toFixed(1)+' s':'—')+
 '</td><td>'+r.count+'</td><td>'+(seen?result:'—')+'</td></tr>';
}
async function refresh(){
 try{
  const response=await fetch('/api/status',{cache:'no-store',signal:AbortSignal.timeout(2500)});
  if(!response.ok)throw Error('HTTP '+response.status);
  const s=await response.json();
  document.getElementById('connection').textContent=s.ready?'Connected · Gateway running':'Connected · CAN initialization failed';
  document.getElementById('gm').innerHTML=s.readings.slice(0,6).map((r,i)=>row(r,i)).join('')+
   s.readings.slice(23,28).map((r,i)=>row(r,i+23)).join('');
  document.getElementById('holley').innerHTML=s.readings.slice(6,9).map((r,i)=>row(r,i+6)).join('');
  const publicationStates=['Waiting for publisher','Blocked by RPM','Blocked by average AFR',
   'Blocked by fuel flow','Blocked by MAP','Blocked by barometric pressure','Blocked by ethanol %',
   'Blocked by zero RPM, MAP, or barometric pressure',
   'Blocked by a non-finite estimate','Publishing every 19 ms when ready'];
  document.getElementById('powerPublication').textContent=publicationStates[s.powerPublication]||'Publisher status unavailable';
  const powerInputNames=['RPM','AFR','fuel flow','MAP','barometric pressure','ethanol'];
  document.getElementById('powerStaleEvents').textContent='Stale input events since boot · '+
   powerInputNames.map((name,i)=>name+' '+s.powerStaleEvents[i]).join(' · ');
  document.getElementById('estimates').innerHTML=s.readings.slice(9,13).map((r,i)=>row(r,i+9)).join('');
  document.getElementById('fuelEconomy').innerHTML=s.readings.slice(28).map((r,i)=>row(r,i+28)).join('');
  document.getElementById('estimateInputs').innerHTML=s.readings.slice(13,23).map((r,i)=>row(r,i+13)).join('');
  document.getElementById('stats').textContent='CAN2 completed '+s.ok+' · pending timeouts '+s.pending+
   ' · no buffer '+s.noBuffer+' · other errors '+s.other+' · TEC '+s.tec+' · EFLG 0x'+
   s.errors.toString(16).padStart(2,'0')+' · RX0 overflow '+s.can2Rx0Overflows+
   ' · RX1 overflow '+s.can2Rx1Overflows+' | CAN1 queue failures '+s.can1Failures+' · RX missed '+s.missed;
 }catch(e){
  document.getElementById('connection').textContent='Disconnected · displayed values are frozen';
  document.querySelectorAll('tbody td:nth-child(5)').forEach(e=>{e.className='stale';e.textContent='Offline'});
 }finally{setTimeout(refresh,200)}
}
refresh();
</script></html>
)HTML";

void serveDashboardStatus()
{
  DashboardState snapshot;
  portENTER_CRITICAL(&dashboardLock);
  snapshot = dashboard;
  portEXIT_CRITICAL(&dashboardLock);
  const uint32_t now = millis();
  String json;
  json.reserve(2500);
  json = "{\"ready\":";
  json += snapshot.ready ? "true" : "false";
  json += ",\"powerPublication\":" + String(static_cast<unsigned>(snapshot.powerPublication));
  json += ",\"powerStaleEvents\":[";
  for (unsigned i = 0; i < PowerInputCount; ++i)
  {
    if (i) json += ',';
    json += String(snapshot.powerStaleEvents[i]);
  }
  json += ']';
  json += ",\"ok\":" + String(snapshot.can2Ok);
  json += ",\"pending\":" + String(snapshot.can2Pending);
  json += ",\"noBuffer\":" + String(snapshot.can2NoBuffer);
  json += ",\"other\":" + String(snapshot.can2Other);
  json += ",\"can2Rx0Overflows\":" + String(snapshot.can2Rx0Overflows);
  json += ",\"can2Rx1Overflows\":" + String(snapshot.can2Rx1Overflows);
  json += ",\"tec\":" + String(snapshot.tec);
  json += ",\"errors\":" + String(snapshot.errors);
  json += ",\"can1Failures\":" + String(snapshot.can1Failures);
  json += ",\"missed\":" + String(snapshot.can1Missed);
  const auto &mpg = snapshot.rollingMpg;
  json += ",\"rollingMpg\":{\"miles\":" + String(mpg.miles, 6);
  json += ",\"gallons\":" + String(mpg.gallons, 6);
  const auto &reading = snapshot.readings[DashboardRollingMpg];
  json += ",\"mpg\":";
  if (reading.count && reading.result == DashboardSampleOk)
    json += String(reading.value, 4);
  else
    json += "null";
  json += ",\"saves\":" + String(mpg.saves);
  json += mpg.saved ? ",\"saved\":true" : ",\"saved\":false";
  json += mpg.restored ? ",\"restored\":true}" : ",\"restored\":false}";
  json += ",\"readings\":[";
  for (unsigned i = 0; i < DashboardReadingCount; ++i)
  {
    const ParameterReading &r = snapshot.readings[i];
    if (i) json += ',';
    json += "{\"value\":" + String(r.value, 4);
    json += ",\"age\":" + String(uint32_t(now - r.updated));
    json += ",\"count\":" + String(r.count);
    json += ",\"result\":" + String(r.result);
    json += ",\"data\":[";
    for (byte j = 0; j < r.length; ++j)
    {
      if (j) json += ',';
      json += String(r.data[j]);
    }
    json += "]}";
  }
  json += "]}";
  dashboardServer.sendHeader("Cache-Control", "no-store");
  dashboardServer.send(200, "application/json", json);
}

namespace GatewayBluetooth
{
uint32_t pairingCode();
}

void dashboardTask(void *)
{
  const String password = DashboardOta::loadPassword(DashboardPassword);
  if (!DashboardOta::validPassword(password))
  {
    Serial.println("Set DashboardPassword in Dashboard.h to 8–63 printable ASCII characters");
    vTaskDelete(nullptr);
    return;
  }
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(DashboardSsid, password.c_str()))
  {
    Serial.println("Dashboard Wi-Fi initialization failed");
    vTaskDelete(nullptr);
    return;
  }
  Serial.print("Dashboard address: http://");
  Serial.println(WiFi.softAPIP());
  dashboardServer.on("/", HTTP_GET, []() {
    dashboardServer.send_P(200, "text/html", DashboardPage);
  });
  dashboardServer.on("/api/status", HTTP_GET, serveDashboardStatus);
  DashboardOta::begin(dashboardServer, password.c_str(), GatewayBluetooth::pairingCode);
  dashboardServer.begin();
  for (;;)
  {
    dashboardServer.handleClient();
    if (DashboardOta::rebootRequested)
    {
      vTaskDelay(pdMS_TO_TICKS(350));
      ESP.restart();
    }
    vTaskDelay(pdMS_TO_TICKS(5) + 1);
  }
}
