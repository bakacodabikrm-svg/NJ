// Integration in a real, isolated Chromium tab. All device and action endpoints are mocks.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { existsSync } from 'node:fs';
import { mkdtemp, readFile, rm } from 'node:fs/promises';
import os from 'node:os';
import path from 'node:path';
import { once } from 'node:events';
import http from 'node:http';
import { setTimeout as delay } from 'node:timers/promises';

const chromium = [process.env.CHROMIUM_PATH,'C:/Program Files/Google/Chrome/Application/chrome.exe',
  'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe'].find(p=>p&&existsSync(p));
async function until(check){
  for(let n=0;n<100;n++){const ok=await check();if(ok)return ok;await delay(50);}
  throw Error('timed out waiting for mock workbench');
}

test('start awaiting HTTP and stalled history still allow stopping on the training tab', {skip:!chromium}, async()=>{
  let generation=0, starts=0, stops=0, delayedStart, stateQueries=0;
  let dedicated=false,freezeControl=false,mainHeld=0,coldControl,stopPosts=[],motionPosts=[],preflights=0;
  let origin,extendedJog=false,rightRange=null,visionOnline=true;
  const actionServer=async (routes,received)=>{
    const lane=http.createServer(async(req,res)=>{
      if(req.method==='OPTIONS'){++preflights;res.writeHead(403);res.end();return;}
      if(!routes.includes(req.url)){res.writeHead(404);res.end();return;}
      assert.equal(req.headers.origin,origin);
      assert.equal(req.headers['content-type'],'text/plain');
      res.setHeader('Access-Control-Allow-Origin',origin);
      const chunks=[];for await(const chunk of req)chunks.push(chunk);
      const body=JSON.parse(Buffer.concat(chunks));
      assert.equal(body.token,'boot-token');
      received.push({url:req.url,body,res});
      if(['/actions/jog','/actions/forward','/actions/train-loop','/actions/torque'].includes(req.url)){
        generation++;res.end(JSON.stringify({ok:true,result:{generation,message:'written'}}));
      } // Hold stop/start until released by the test.
    });
    lane.listen(0,'127.0.0.1');await once(lane,'listening');
    return lane;
  };
  const stopLane=await actionServer(['/actions/stop'],stopPosts);
  const motionLane=await actionServer(['/actions/start','/actions/jog','/actions/forward','/actions/train-loop','/actions/torque'],motionPosts);
  const stopURL='http://127.0.0.1:'+stopLane.address().port+'/actions/stop';
  const motionURL='http://127.0.0.1:'+motionLane.address().port+'/actions';
  const server=http.createServer(async(req,res)=>{
    const message=obj=>{res.setHeader('Content-Type','application/json');res.end(JSON.stringify(obj));};
    if(req.url==='/api/state'){stateQueries++;return;} // An unresponsive training/history snapshot.
    if(req.url==='/api/control'){
      const answer=()=>message({token:dedicated?'boot-token':'mock',x5:visionOnline,ticket:{generation,at:1,connection:1},
        chassis:{can_start:true,can_jog:true,jog_right2200_supported:extendedJog,ridge_jog_supported:extendedJog,
                 jog_range_mm:[20,1000],jog_right_max_mm:rightRange,
                 jog_speed_max_mm_s:extendedJog?470:null,
                 jog_torque_max_ma:extendedJog?3000:null,can_set_torque:extendedJog,
                 train_adaptive_mm:extendedJog?3000:null,train_adaptive_speed_max_mm_s:extendedJog?550:null,
                 train_supported:extendedJog,scored_training_supported:extendedJog,
                 can_calibrate_forward:true,can_stop:false,port_open:true}});
      if(freezeControl){coldControl=answer;return;}
      answer();return;
    }
    if(req.url.startsWith('/held/')){mainHeld++;return;}
    if(req.url==='/actions/start'){starts++;delayedStart=res;return;}
    if(req.url==='/actions/stop'){stops++;generation++;return message({ok:true,result:{message:'mock stop'}});}
    const names={'/':'index.html','/app.js':'app.js','/style.css':'style.css'};
    if(!names[req.url]){res.writeHead(404);return res.end();}
    res.setHeader('Content-Type',{'/':'text/html; charset=utf-8','/app.js':'text/javascript','/style.css':'text/css'}[req.url]);
    let content=await readFile(new URL('../x5/field_web/'+names[req.url],import.meta.url),'utf8');
    if(dedicated && req.url==='/')content=content.replace('__STOP_URL__',stopURL)
      .replace('__MOTION_URL__',motionURL).replace('__FIELD_SESSION__','boot-token');
    res.end(content);
  });
  server.listen(0,'127.0.0.1');
  await once(server,'listening');
  origin='http://127.0.0.1:'+server.address().port;
  const tmp=await mkdtemp(path.join(os.tmpdir(),'field-browser-test-'));
  const proc=spawn(chromium,['--headless=new','--disable-gpu','--no-first-run','--disable-extensions',
    '--disable-background-networking','--remote-debugging-port=0','--user-data-dir='+tmp,'about:blank'],
    {windowsHide:true,stdio:'ignore'});
  let socket;
  try{
    const port=await until(async()=>{try{return (await readFile(path.join(tmp,'DevToolsActivePort'),'utf8')).split(/\r?\n/)[0];}catch{return false;}});
    const targets=await (await fetch('http://127.0.0.1:'+port+'/json/list')).json();
    socket=new WebSocket(targets.find(t=>t.type==='page').webSocketDebuggerUrl);
    await once(socket,'open');
    let sequence=0;
    const requests=new Map();
    socket.addEventListener('message',event=>{const m=JSON.parse(event.data);requests.get(m.id)?.(m);requests.delete(m.id);});
    const cdp=(method,params)=>new Promise(resolve=>{
      const id=++sequence;requests.set(id,resolve);socket.send(JSON.stringify({id,method,params}));
    });
    const js=async expression=>{
      const r=await cdp('Runtime.evaluate',{expression,returnByValue:true});
      assert.equal(r.result.exceptionDetails,undefined,expression);
      return r.result.result.value;
    };
    await cdp('Page.navigate',{url:'http://127.0.0.1:'+server.address().port+'/'});
    await until(()=>js("document.getElementById('start')?.dataset.available==='true'"));
    assert.ok(stateQueries>0);
    await js("document.getElementById('start').click()");
    await until(()=>starts===1);
    await js("document.querySelector('[data-page=learn]').click()");
    assert.equal(await js("document.getElementById('quickStop').hidden || document.getElementById('quickStop').disabled"),false);
    await js("document.getElementById('quickStop').click()");
    await until(()=>stops===1);
    await js("data={x5:true,age:0,vision:{state:'detected',targets:[{mark:3,depth_mm:292,height_mm:420.4,required_stroke_mm:202.92,excess_mm:2.92,stroke_limit_mm:200,reason:'out_of_reach'}]}}; showVision()");
    assert.match(await js("document.getElementById('decision').textContent"),/超出 200 mm 行程 2.9 mm/);
    assert.match(await js("document.getElementById('decision').textContent"),/沿伸缩轴/);
    assert.equal(await js("document.getElementById('depth').textContent"),'292 mm');
    delayedStart.end(JSON.stringify({ok:true,result:{message:'late start response'}}));
    await delay(60);
    assert.equal(await js("document.getElementById('toast').textContent"),'mock stop');
    assert.equal(starts,1);

    // Before either state endpoint returns, stop has its own HTTP port and session.
    dedicated=true;freezeControl=true;
    await cdp('Page.navigate',{url:origin+'/'});
    await until(()=>!!coldControl);
    await js("document.getElementById('stop').click()");
    await until(()=>stopPosts.length===1);
    await js("document.getElementById('quickStop').click()");
    await until(()=>stopPosts.length===2);
    for(const {res} of stopPosts)res.end(JSON.stringify({ok:true,result:{message:'written'}}));
    freezeControl=false;generation++;coldControl();
    await until(()=>js("document.getElementById('start').dataset.available==='true'"));
    for(const [id,expected] of [['left','left'],['right','right'],['forward',null]]){
      const before=motionPosts.length;
      await js("document.getElementById('"+id+"').click()");
      await until(()=>motionPosts.length===before+1);
      const entry=motionPosts.at(-1);
      assert.equal(entry.url,expected?'/actions/jog':'/actions/forward');
      if(expected)assert.deepEqual([entry.body.direction,entry.body.mm],[expected,100]);
      assert.ok(entry.body.ticket);
      await until(()=>js("document.getElementById('start').dataset.available==='true'"));
    }
    await js("document.getElementById('right2200').click()");
    assert.equal(motionPosts.length,3);
    extendedJog=true;visionOnline=false;
    await js("pollControl();document.getElementById('mm').value=1700");
    await until(()=>js("document.getElementById('right2200').dataset.available==='true'"));
    await js("document.getElementById('right2200').click()");
    await until(()=>motionPosts.length===4);
    assert.deepEqual([motionPosts[3].url,motionPosts[3].body.direction,motionPosts[3].body.mm],['/actions/jog','right',2200]);
    assert.equal(motionPosts[3].body.guide,'ridge');
    assert.equal(motionPosts[3].body.rear_mm,10);
    assert.ok(motionPosts[3].body.ticket);
    assert.match(await js("jogTime('DONE',8000,'RIGHT',2200)"),/8 秒达标/);
    assert.match(await js("jogTime('DONE',8001,'LEFT',2200)"),/超过 8 秒/);
    assert.doesNotMatch(await js("jogTime('STOPPED',300,'RIGHT',2200)"),/达标/);
    const slowGroup={on_target:0,best_scored:{mean_score:96,slowest_ms:8001}};
    const scoredText=await js(`renderTrials(${JSON.stringify({reports:[],ranking:{complete:true,target_met:false,
      best:{RIGHT:null,LEFT:null},directions:{RIGHT:slowGroup,LEFT:slowGroup}}})}); $('trialScores').textContent`);
    assert.match(scoredText,/五趟均超过 8 秒/);
    assert.match(scoredText,/8\.001 s/);
    assert.doesNotMatch(scoredText,/已选用/);
    const adaptiveText=await js(`renderTrials(${JSON.stringify({adaptive:true,completed_pairs:5,goal_mm:3000,current_ma:3000,
      target_ms:10000,yaw_target_deg:2,reports:[{eligible:false,excluded:['overtime'],score:null,within_target:false,direction:'RIGHT',
        target_ms:10000,within_yaw_target:false,metrics:{duration_ms:10001,yaw_peak_deg:2.13}}],
        ranking:{attempts_complete:true,complete:false,target_met:false,
        best:{RIGHT:null,LEFT:null},directions:{RIGHT:{overtime:5},LEFT:{overtime:5}}}})}); $('trialScores').textContent`);
    assert.match(adaptiveText,/3000 mm \/ 10 秒/);
    assert.match(adaptiveText,/无效 · 超过 10 秒.*10\.001 s/);
    assert.match(adaptiveText,/最大偏航 2\.13°（超过 2°）/);
    assert.match(adaptiveText,/超过 10 秒的无效成绩 5 趟/);
    // Both ridge travel and training require a valid rear overhang.
    await until(()=>js("document.getElementById('right2200').dataset.available==='true'"));
    for(const value of ['', '-1', '201','12.5']){
      await js(`$('rearOver').value=${JSON.stringify(value)};$('rearOver').oninput();$('trainLoop').click();$('right2200').click()`);
      assert.equal(motionPosts.length,4);
      assert.equal(await js("$('trainLoop').dataset.available"),'false');
      assert.equal(await js("$('right2200').dataset.available"),'false');
    }
    await js("$('rearOver').value=12;$('rearOver').oninput();$('trainLoop').click()");
    await until(()=>motionPosts.length===5);
    assert.equal(motionPosts[4].url,'/actions/train-loop');
    assert.equal(motionPosts[4].body.rear_mm,12);
    assert.equal(motionPosts[4].body.adaptive,true);
    assert.ok(motionPosts[4].body.ticket);
    rightRange=4000;
    await js("pollControl();$('mm').value=4000;$('mm').oninput()");
    await until(()=>js("$('right').dataset.available==='true'&&!$('jogSpeed').disabled"));
    assert.equal(await js("$('left').dataset.available"),'false');
    assert.match(await js("$('jogBounds').textContent"),/左移 20～1000 mm，右移 20～4000 mm/);
    await js("$('left').click();$('mm').value=4001;$('mm').oninput();$('right').click()");
    assert.equal(motionPosts.length,5);
    await js("$('mm').value=4000;$('mm').oninput();$('jogSpeed').value=471;$('jogSpeed').oninput();$('right').click()");
    assert.equal(motionPosts.length,5);
    await js("$('jogSpeed').value=400;$('jogSpeed').oninput();$('right').click()");
    await until(()=>motionPosts.length===6);
    assert.deepEqual(
      [motionPosts[5].body.direction,motionPosts[5].body.mm,motionPosts[5].body.guide,motionPosts[5].body.rear_mm,motionPosts[5].body.speed_mm_s],
      ['right',4000,'auto',12,400]
    );
    await until(()=>js("!$('torqueApply').disabled"));
    await js("$('torqueCurrent').value=5000;$('torqueCurrent').oninput();$('torqueApply').click()");
    assert.equal(motionPosts.length,6);
    await js("$('torqueCurrent').value=2500;$('torqueCurrent').oninput();$('torqueApply').click()");
    await until(()=>motionPosts.length===7);
    assert.equal(motionPosts[6].url,'/actions/torque');
    assert.equal(motionPosts[6].body.ma,2500);
    visionOnline=true;await js("pollControl()");
    await until(()=>js("document.getElementById('start').dataset.available==='true'"));
    // Occupy all six HTTP/1.1 connections on the dashboard origin, then dispatch
    // one motion and a stop while the motion response is also deliberately held.
    await js("for(let n=0;n<12;n++)fetch('/held/'+n).catch(()=>{});");
    await until(()=>mainHeld>=5);
    await js("document.getElementById('start').click()");
    await until(()=>motionPosts.length===8);
    assert.ok(motionPosts[7].body.ticket);
    await js("document.getElementById('start').click()");
    assert.match(await js("document.getElementById('toast').textContent"),/本次动作未发送/);
    await js("document.querySelector('[data-page=runs]').click();document.getElementById('quickStop').click()");
    await until(()=>stopPosts.length===3);
    assert.equal(motionPosts.length,8);
    assert.equal(preflights,0);
    stopPosts[2].res.end(JSON.stringify({ok:true,result:{message:'written'}}));
    motionPosts[7].res.end(JSON.stringify({ok:true,result:{message:'late start response'}}));
  }finally{
    socket?.close();proc.kill();
    for(const endpoint of [server,motionLane,stopLane]){endpoint.closeAllConnections();endpoint.close();}
    if(path.dirname(tmp)===os.tmpdir()&&path.basename(tmp).startsWith('field-browser-test-')){
      await rm(tmp,{recursive:true,force:true,maxRetries:8,retryDelay:250});
    }
  }
});
