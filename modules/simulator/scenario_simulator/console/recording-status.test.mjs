import assert from 'node:assert/strict';
import {requireRecording} from './case-manager.mjs';
assert.doesNotThrow(()=>requireRecording({enabled:true,error:''}));
assert.doesNotThrow(()=>requireRecording({enabled:false,finalized:true,complete:true,error:''},{final:true}));
for(const status of [null,{enabled:false,error:''},{enabled:false,finalized:true,error:'recording size limit reached'},{enabled:true,error:'recording write failed: inputs'}]){
  assert.throws(()=>requireRecording(status),{code:'RECORDING_INCOMPLETE'});
}
for(const status of [{finalized:false},{finalized:true,complete:false},{finalized:true,error:'recording stopped: insufficient disk space'}]){
  assert.throws(()=>requireRecording(status,{final:true}),{code:'RECORDING_INCOMPLETE'});
}
console.log('PASS recording status: running, complete, disabled, limit, low-space and write errors');
