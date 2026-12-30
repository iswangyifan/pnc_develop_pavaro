import {test} from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import os from 'node:os';
import {requireCurrentScene} from './case-manager.mjs';

test('队列比较当前场景，忽略其他场景或空白，拒绝动作差异',()=>{
  const dir=fs.mkdtempSync(path.join(os.tmpdir(),'scene-version-'));
  try {
    const file=path.join(dir,'library.pb.txt');
    const c={id:913,library_pbtxt:'scenario { id: 913 name: "old" object { id: 1 action { type: CRUISE duration_sec: 5 } } }'};
    fs.writeFileSync(file,'scenario { id: 914 }\n'+c.library_pbtxt+'\n');
    requireCurrentScene(c,file);
    fs.writeFileSync(file,c.library_pbtxt.replace('sec: 5','sec: 7'));
    assert.throws(()=>requireCurrentScene(c,file),/版本不一致/);
  } finally {fs.rmSync(dir,{recursive:true,force:true});}
});
