/** HMI の保存状態と校正操作を模擬 API で検証する。node test/test_hmi_ui.js で実行する。 */
const fs = require('fs');
const path = require('path');
const vm = require('vm');
const assert = require('assert');
const html = fs.readFileSync(path.join(__dirname, '../hmi/index.html'), 'utf8');
const elements = {};
function element(id) {
  return elements[id] ||= {
    id, value: '', textContent: '', disabled: false, hidden: false, dataset: {},
    classList: {add() {}, remove() {}}, append() {}, replaceChildren() {}, add() {},
    clientWidth: 640, clientHeight: 400,
    getContext() { return {setTransform() {}, clearRect() {}, beginPath() {}, moveTo() {}, lineTo() {}, stroke() {}, fillRect() {}}; }
  };
}
const settings = {servo:{center_deg:90,sign:1},lidar:{x_m:0,y_m:0,z_m:.142,height_m:.0325,roll_rad:0,pitch_rad:0,yaw_rad:0,time_offset_s:0},imu:{gyro_bias:[0,0,0],accel_bias:[0,0,0]}};
let state = {capture_phase:'idle',topics:{}};
const calls = [];
const context = {
  document: {getElementById:element,createElement:()=>element(Math.random()),querySelectorAll:()=>[]},
  window:{devicePixelRatio:1}, Option:function(text,value){this.value=value;}, structuredClone, Math, Number, String, JSON, Error, Promise,
  requestAnimationFrame(){},setInterval(){},
  fetch:async(url, options)=>{
    const body = options?.body && JSON.parse(options.body);
    calls.push({url,body});
    let data;
    if(url==='/api/calibration') data={active:settings,candidate:settings};
    else if(url==='/api/state') data=state;
    else if(url==='/api/preview') data={points:[],scan:[[1,0]],front_range_m:1.234,direction:1};
    else if(url==='/api/sessions') data={sessions:[{id:'abc'}]};
    else if(url==='/api/sessions/abc') data={id:'abc',path:'/data/abc',metadata:{calibration:null,calibration_error:'静的TF未受信'},timeline:[{time:0,points:[[1,2,3]],direction:-1,scan:[[1,0]]}]};
    else if(url==='/api/sessions/abc/project') data={baseline:[],candidate:[],baseline_error_mm:2,candidate_error_mm:null};
    else if(url==='/api/calibration/servo/sweep') data={amplitude_deg:12, period_s:3, max_amplitude_deg:17,min_deg:75,max_deg:99};
    else if(url==='/api/calibration/servo/zero') data={center_deg:87};
    else if(url==='/api/calibration/imu') data={candidate:settings,faces:['x+'],result:{gyro_before:[1,2,3],gyro_after:[0,0,0],samples:42}};
    else data={ok:true};
    return {ok:true,json:async()=>data};
  }
};
vm.createContext(context);
vm.runInContext(html.match(/<script>([\s\S]*)<\/script>/)[1],context);
(async()=>{
  await new Promise(resolve=>setImmediate(resolve));
  state={capture_phase:'saving',last_session:'abc',topics:{}};
  await vm.runInContext('updateState()',context);
  assert(!calls.some(c=>c.url==='/api/sessions/abc'), '保存中はレビューを開かない');
  state={capture_phase:'saved',last_session:'abc',topics:{},point_count:1,frame_count:1,elapsed_s:2};
  await vm.runInContext('updateState()',context);
  assert(calls.some(c=>c.url==='/api/sessions/abc'), '保存完了後にレビューを開く');
  assert.match(element('saveResult').textContent,/\/data\/abc/);
  assert.equal(element('recordedCalibration').textContent,'静的TF未受信');
  element('wallDistance').value='1.200';element('wallDistance').oninput();
  assert.match(element('frontDistance').textContent,/34\.0 mm/);
  element('height_m').value='.04';
  await element('projectCalibration').onclick();
  assert.equal(calls.find(c=>c.url.endsWith('/project')).body.candidate.lidar.height_m,.04);
  assert.match(element('projectResult').textContent,/算出できません/);
  await element('servoZero').onclick();
  assert(calls.some(c=>c.url==='/api/calibration/servo/zero'));
  assert(!calls.some(c=>c.url==='/api/calibration'&&c.body?.action==='apply'));
  assert.match(element('calResult').textContent,/87°.*Arduino に保存/);
  await element('sweepRead').onclick();
  assert.equal(element('sweepAmplitude').value,12);
  assert.equal(element('sweepPeriod').value,3);
  await element('sweepSave').onclick();
  assert.deepEqual(calls.find(c=>c.url==='/api/calibration/servo/sweep'&&c.body.action==='save').body,
    {action:'save',amplitude_deg:12,period_s:3});
  assert.match(element('sweepResult').textContent,/75〜99°、往復 3 秒/);
  await element('imuMeasure').onclick();
  assert(calls.some(c=>c.url==='/api/calibration/imu'&&c.body.action==='static'));
  assert.match(element('imuFaces').textContent,/x\+/);
  state={capture_phase:'waiting',topics:{}};
  await vm.runInContext('updateState()',context);
  assert.equal(element('stop').disabled,false);
  console.log('HMI UI: 保存状態、距離差、候補比較、IMU、待機解除 OK');
})().catch(error=>{console.error(error);process.exitCode=1;});
