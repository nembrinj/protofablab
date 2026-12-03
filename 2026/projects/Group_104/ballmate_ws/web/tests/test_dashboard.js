// Test the actual browser heartbeat code in an isolated Node VM.
const fs = require('fs');
const vm = require('vm');
const assert = require('assert/strict');
const path = require('path');
const source = fs.readFileSync(path.join(__dirname,'../static/app.js'),'utf8');
const prefix = source.slice(0,source.indexOf('async function startMarkerSearch'));
const context = vm.createContext({
    console, AbortSignal, setInterval: () => 7, clearInterval: () => {},
    document:{getElementById:()=>({classList:{toggle:()=>{}}})},
    fetch:async()=>({ok:true,json:async()=>({message:'Started'})})
});
(async()=>{
    vm.runInContext(prefix, context);
    assert.equal(vm.runInContext("connectionLabel({robot:false,ros_health:{publishers:{'/scan':1,'/odom':1}}})",context),'Robot: waiting for sensors');
    assert.equal(vm.runInContext("connectionLabel({robot:false,ros_health:{publishers:{'/scan':0,'/odom':0}}})",context),'Robot offline');
    assert.equal(vm.runInContext("connectionLabel({robot:true,ros_health:{sensor_paused:true}})",context),'Robot paused: sensors');
    assert.equal(vm.runInContext("connectionLabel({robot:true,ros_health:{sensor_paused:false}})",context),'Robot connected');
    // Isolate status rendering; motion status processing is tested separately.
    vm.runInContext('refresh = async()=>{};',context);
    await vm.runInContext("startAutonomy('mission/drive',['mission_place'])",context);
    assert.equal(vm.runInContext('exploreTimer',context),7);
    vm.runInContext("acceptMotionStatus({mode:'idle',message:'Ready'}, motionVersion-1)",context);
    vm.runInContext("acceptMotionStatus({mode:'idle',message:'Ready'}, motionVersion-1)",context);
    assert.equal(vm.runInContext('exploreTimer',context),7,'stale poll must not stop heartbeat');
    vm.runInContext("acceptMotionStatus({mode:'mission_place'},motionVersion)",context);
    context.fetch = async()=>{throw Error('one lost packet')};
    await vm.runInContext('heartbeatPulse()',context);
    assert.equal(vm.runInContext('exploreTimer',context),7,'one HTTP failure must not cancel heartbeat');
    vm.runInContext("acceptMotionStatus({mode:'idle',message:'Complete'},motionVersion)",context);
    assert.equal(vm.runInContext('exploreTimer',context),7,'one idle poll is not enough');
    vm.runInContext("acceptMotionStatus({mode:'idle',message:'Complete'},motionVersion)",context);
    assert.equal(vm.runInContext('exploreTimer',context),null);
    console.log('Dashboard heartbeat regression checks passed.');
})().catch(err=>{console.error(err);process.exitCode=1;});
