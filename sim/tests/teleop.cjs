// Optional Node test. No npm install needed.
const assert=require('node:assert/strict');
const read=require('node:fs').readFileSync;
const convert=require('../web/recording.js');
const csv=read(__dirname+'/../examples/synthetic-teleop.csv','utf8');
const a=convert(csv,['C',1],'test');
assert.equal(a.ticks,125);
assert.equal(a.points.length,126);
assert.equal(a.points[5][0],-12.742);
assert.equal(a.points[25][1],53);
assert.equal(a.points[75][0],-18.742);
assert.equal(a.points[100],null);
assert(a.gaps>0);
assert(!a.tape.includes('fictional'));
assert.equal(a.tape.trim().split('\n')[37],'0,0,0,8');
assert.throws(()=>convert('x',['C',1],'test'));
assert.throws(()=>convert(csv.replace('0.5,0,0','1.2,0,0'),['C',1],'test'));
console.log('TeleOp import passed');
