'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const src=require('node:fs').readFileSync(require.resolve('./web/app.js'),'utf8');
const ctx={};require('node:vm').runInNewContext(src.slice(src.indexOf('function wifiStatus('),src.indexOf('function monitorWifi(')),ctx);
test('Wi-Fi health highlights slow links even with strong signal and never labels stale data good',()=>{
 const status=(s,rtt=38)=>ctx.wifiStatus(s,rtt)[1];
 const good={signal:-58,connected:true};
 assert.equal(status(good),'live');
 assert.equal(status(good,550),'fault');
 assert.equal(status({...good,signal:-81}),'fault');
 assert.equal(status({...good,failed:4}),'waiting');
 assert.equal(status(null),'waiting');
 assert.equal(status({connected:false}),'fault');
});
test('shows passive rates in meaningful units and gaps as gaps',()=>{
 assert.equal(ctx.wifiRate(null),'—');
 assert.equal(ctx.wifiRate(0),'0 Mbps');
 assert.equal(ctx.wifiRate(.234),'234 kbps');
 assert.equal(ctx.wifiRate(1.338),'1.34 Mbps');
 assert.equal(ctx.wifiRate(292.5,true),'292.5 Mbps');
});
