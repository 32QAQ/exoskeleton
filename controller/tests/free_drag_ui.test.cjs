const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const {test} = require('node:test');

function page() {
  const elements = new Map();
  const $ = id => {
    if (!elements.has(id)) elements.set(id, {value:'', checked:false, disabled:false, textContent:'', innerHTML:'',
      handlers:{}, addEventListener(event, fn){this.handlers[event]=fn;}, reportValidity(){return true;}});
    return elements.get(id);
  };
  const nodes = [
    {port:0, id:1, model:'5036_0', firmware:'0.6.5'},
    {port:0, id:2, model:'5036_0', firmware:'0.6.5'},
    {port:0, id:3, model:'4530_0', firmware:'0.6.6'},
    {port:0, id:4, model:'3532_0', firmware:'0.6.6'},
    {port:0, id:9, model:'unknown', firmware:'0.0.0'},
    {port:1, id:1, model:'5036_0', firmware:'0.6.5'},
  ].map(n=>({...n,online:true,fault:0,velocity_rpm:0,torque_nm:.33}));
  const motors=Object.fromEntries(nodes.map(n=>[`${n.port}:${n.id}`,n.model==='unknown'?null:{
    assist_cap_nm:n.model==='5036_0'?1.2:n.model==='4530_0'?.4:.12,
    breakaway_cap_nm:n.model==='5036_0'?3:n.model==='4530_0'?1:.3,
    fade_start_rpm:40,fade_stop_rpm:60,defaults:{coulomb_nm:.05,breakaway_nm:.2},
    calibration_available:n.model==='3532_0',saved:false
  }]));
  const state={connected:true,allow_control:true,nodes,buses:{0:{fault:0,tx_errors:0,rx_errors:0}},free_drag:{motors,active:[]}};
  const context=vm.createContext({$,state,selectedPort:0,busy:false,key:n=>`${n.port}:${n.id}`,esc:String});
  vm.runInContext(fs.readFileSync(path.join(__dirname,'../static/free_drag.js'),'utf8'),context);
  const render=()=>vm.runInContext('renderFreeDrag()',context);
  const select=id=>{$('drag-motor').value=`0:${id}`;$('drag-motor').handlers.change();};
  const edit=(id,value)=>{$(id).value=String(value);$(id).handlers.input();};
  return {$,state,context,render,select,edit};
}

test('all discovered models and IDs are visible; 5036 firmware 0.6.5 enables manual tuning',()=>{
  const {$,select,render}=page();
  const options=$('drag-motor').innerHTML;
  for(const id of [1,2,3,4,9])assert.ok(options.includes(`value="0:${id}"`));
  assert.ok(!options.includes('value="1:1"'));
  assert.equal($('drag-motor').value,'0:1');
  $('drag-ready').checked=true;render();
  assert.equal($('drag-tune').disabled,false);
  assert.equal($('drag-baseline').disabled,false);
  assert.equal($('drag-calibrate').disabled,true);
  assert.equal($('drag-friction').max,1.2);
  select(9);
  assert.equal($('drag-tune').disabled,true);
  assert.match($('drag-state').textContent,/型号尚未适配/);
});

test('different IDs of the same model retain separate drafts through polling and switching',()=>{
  const {$,edit,select,render}=page();
  edit('drag-friction',.3);edit('drag-breakaway',.7);
  render();
  assert.equal($('drag-friction').value,'0.3');
  select(2);
  assert.equal(Number($('drag-friction').value),.05);
  edit('drag-friction',.4);edit('drag-breakaway',.9);
  select(1);
  assert.equal(Number($('drag-friction').value),.3);
  assert.equal(Number($('drag-breakaway').value),.7);
  select(2);
  assert.equal(Number($('drag-breakaway').value),.9);
});

test('replacing a model at the same ID does not inherit its draft',()=>{
  const {$,state,edit,render}=page();
  edit('drag-friction',.3);edit('drag-breakaway',.7);
  state.nodes[0].model='3532_0';state.nodes[0].firmware='0.6.6';
  state.free_drag.motors['0:1']=state.free_drag.motors['0:4'];render();
  assert.equal(Number($('drag-friction').value),.05);
  assert.equal($('drag-friction').max,.12);
});

test('saved per-ID settings populate a freshly loaded selection',()=>{
  const {$,state,select}=page();
  state.free_drag.motors['0:2'].defaults={coulomb_nm:.22,breakaway_nm:.55};
  state.free_drag.motors['0:2'].saved=true;
  select(2);
  assert.equal(Number($('drag-friction').value),.22);
  assert.equal(Number($('drag-breakaway').value),.55);
  assert.match($('drag-model').textContent,/已保存：持续 0.22/);
});
