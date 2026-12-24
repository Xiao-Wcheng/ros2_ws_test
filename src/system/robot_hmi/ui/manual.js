// Bench client only. This dialog never uses live telemetry or the motion of the 3D model.
(() => {
  'use strict';
  const panel=document.createElement('dialog');
  panel.id='gr-manual-panel';
  panel.setAttribute('aria-labelledby','gr-m-title');
  const el=id=>panel.querySelector('#gr-m-'+id);
  const put=(id,value)=>{
    const node=el(id);
    if(node.textContent!==value)node.textContent=value;
  };
  const icon=id=>`<svg class="ic" aria-hidden="true" viewBox="0 0 24 24"><use href="#ic-${id}"/></svg>`;
  const field=(id,label,unit,value,max)=>`
    <label>${label}<span class="number"><input id="gr-m-${id}" type="number" required min="1" max="${max}"
      step="1" value="${value}" aria-label="${label}（${unit}）"><small>${unit}</small></span></label>`;
  const joint=(id)=>`
    <div class="m-joint"><b>J${id}</b>
      <button id="gr-m-minus${id}" aria-label="关节 ${id} 减小" disabled>−</button>
      <output id="gr-m-j${id}">—</output>
      <button id="gr-m-plus${id}" aria-label="关节 ${id} 增大" disabled>＋</button>
    </div>`;
  // Only static markup. The server's messages go into textContent.
  panel.innerHTML=`
    <div class="m-head">
      <h1 id="gr-m-title">离线联调</h1>
      <strong><svg class="ic" viewBox="0 0 24 24" aria-hidden="true">
        <rect x="4.5" y="10" width="15" height="11" rx="2"/><path d="M8 10V7a4 4 0 0 1 8 0v3m-4 4v3"/>
      </svg>不发送真机指令</strong>
      <span id="gr-m-blockers">仅验证模拟接口时序</span>
      <button id="gr-m-close" aria-label="关闭控制窗口" title="关闭窗口，保留联调会话" autofocus>×</button>
    </div>
    <div class="m-context">
      <strong>${icon('cube')}离线联调</strong>
      <span>仅测试指令与模拟反馈，不连接硬件。本机各窗口共享会话。</span>
      <b id="gr-m-status" role="status"></b>
    </div>
    <div class="m-grid">
      <section>
        <h2>${icon('plc')}底盘单步<small>PLC</small></h2>
        <div class="m-inputs">
          ${field('mm','前后步距','mm',100,500)}
          ${field('bars','横移根数','根',1,10)}
          ${field('long-speed','纵移速度','mm/s',50,100)}
          ${field('lat-speed','横移速度','mm/s',50,100)}
        </div>
        <div class="m-directions">
          <button id="gr-m-forward" disabled>↑　前进</button>
          <button id="gr-m-back" disabled>↓　后退</button>
          <button id="gr-m-left" disabled>←　左移</button>
          <button id="gr-m-right" disabled>→　右移</button>
        </div>
        <div class="m-coords">
          <span>纵向 Y <b id="gr-m-y">—</b></span><span>横向 X <b id="gr-m-x">—</b></span>
        </div>
      </section>
      <section>
        <h2>${icon('arm')}关节单步<small>RML63-III-B</small></h2>
        <label class="m-step">每次点动
          <select id="gr-m-step" aria-label="关节单步角度">
            ${[0.1,0.5,1,2,5].map(d=>`<option value="${d}"${d===1?' selected':''}>${d}°</option>`).join('')}
          </select>
        </label>
        <div class="m-joints">${Array.from({length:6},(_,i)=>joint(i+1)).join('')}</div>
      </section>
      <section>
        <h2>${icon('tie')}绑扎枪<small>MOD880</small></h2>
        <div class="m-binding">
          <div><span>模拟触发位 M62.0</span><b id="gr-m-bit">—</b></div>
          <strong id="gr-m-binding">等待联调</strong>
        </div>
        <div class="m-gun">
          <button id="gr-m-initialize" disabled>初始化</button>
          <button id="gr-m-trigger" disabled>单次触发</button>
          <button id="gr-m-confirm" disabled>人工确认</button>
        </div>
        <div class="m-prompt" id="gr-m-prompt" hidden>
          <strong id="gr-m-question"></strong>
          <div><button id="gr-m-cancel">取消</button><button id="gr-m-accept" class="mainact" disabled>确认</button></div>
        </div>
        <p id="gr-m-note">模拟与现场独立。模拟位 3 秒后回落，需人工核对。实际 M62.0 请看「真机控制」。</p>
      </section>
    </div>
    <div class="m-log"><b>${icon('wave')}联调记录</b>
      <div><div id="gr-m-latest"></div><div id="gr-m-previous"></div></div>
    </div>
    <div class="m-footer">
      <span id="gr-m-error" role="alert" hidden></span>
      <span id="gr-m-hint">正在读取联调状态…</span>
      <button id="gr-m-refresh" hidden>刷新状态</button>
      <button id="gr-m-stop" hidden>取消本步</button>
      <button id="gr-m-reset" hidden>重置联调</button>
      <button id="gr-m-end" hidden>结束联调</button>
      <button id="gr-m-begin" class="mainact" disabled>开始离线联调</button>
    </div>`;
  document.getElementById('grs2601').append(panel);

  const gun={
    initialize:['initial','确认初始化模拟绑扎枪？'],
    trigger:['ready','确认模拟置位一次 M62.0？'],
    confirm:['review','确认已核对模拟结果？']
  };
  const labels={initial:'待初始化',ready:'可单次触发',high:'等待模拟 PLC 清零',review:'待人工确认'};
  const phases={idle:'联调中 · 待命',chassis:'底盘模拟移动',arm:'关节模拟点动',binding:'模拟触发中'};
  const directions=['forward','back','left','right'];
  const settingIds=['mm','bars','long-speed','lat-speed','step'];
  let status=null,request=null,timer,posting=false,choice=null,problem='';
  function valid(s){
    return s?.target==='bench'&&s.hardware_locked===true&&Array.isArray(s.blockers)&&s.blockers.length>0&&
      typeof s.revision==='string'&&s.revision.length>0&&typeof s.active==='boolean'&&
      Object.hasOwn(labels,s.binding)&&Object.hasOwn(phases,s.phase)&&
      s.trigger===(s.binding==='high')&&s.trigger===(s.phase==='binding')&&
      Array.isArray(s.joints_deg)&&s.joints_deg.length===6&&s.joints_deg.every(Number.isFinite)&&
      [s.remaining_ms,s.x_index,s.y_mm].every(Number.isFinite)&&Array.isArray(s.events);
  }
  function render(){
    const s=status,active=!!s?.active,free=active&&!posting&&s.phase==='idle';
    const moving=s?.phase==='chassis'||s?.phase==='arm';
    const allow=free&&!choice&&!s.trigger&&['initial','ready'].includes(s.binding);
    put('status',!s?'联调未连接':!active?'未启动':phases[s.phase]+
      (s.remaining_ms>0?' · '+(s.remaining_ms/1000).toFixed(1)+' s':''));
    if(s)put('blockers',s.blockers.join(' · '));
    el('begin').hidden=active;
    el('begin').disabled=!s||posting||active;
    el('refresh').hidden=!!s||posting;
    for(const id of ['reset','end']){
      el(id).hidden=!active;el(id).disabled=!active||posting||!!choice;
    }
    el('stop').hidden=!moving;
    el('stop').disabled=!moving||!active||posting;
    for(const id of settingIds)el(id).disabled=!allow;
    for(const id of directions)el(id).disabled=!allow;
    put('x',active?s.x_index+' 根':'—');put('y',active?s.y_mm+' mm':'—');
    for(let i=1;i<=6;i++){
      put('j'+i,active?s.joints_deg[i-1].toFixed(1)+'°':'—');
      el('minus'+i).disabled=el('plus'+i).disabled=!allow;
    }
    put('bit',active?(s.trigger?'1':'0'):'—');
    el('bit').dataset.high=String(active&&s.trigger);
    put('binding',active?labels[s.binding]:'等待联调');
    for(const [key,[phase]] of Object.entries(gun)){
      el(key).disabled=!free||!!choice||s.trigger||s.binding!==phase;
      el(key).classList.toggle('mainact',!el(key).disabled);
    }
    el('prompt').hidden=!choice;el('note').hidden=!!choice;
    el('accept').disabled=!choice||!free;
    if(choice)put('question',gun[choice.action][1]);
    put('latest',s?.events[0]||'暂无记录');
    put('previous',s?.events[1]||'');
    el('error').hidden=!problem;el('hint').hidden=!!problem;
    put('error',problem);
    put('hint',!active?'启动后可逐项测试，所有读数均为模拟值。':
      moving?'取消仅丢弃当前联调步骤，不会停止实机。':
      s.binding==='high'?'绑扎枪已触发，等待模拟回落。':
      s.binding==='review'?'请核对模拟结果并完成人工确认。':
      '每次点击执行一步。关闭窗口保留会话，结束联调清空模拟状态。');
  }

  // Only a fresh, explicitly confirmed action may be posted. Never replay a
  // timed-out request or transfer a pending confirmation to a newer revision.
  async function sync(body){
    if(!panel.open||posting)return;
    clearTimeout(timer);
    request?.abort();
    const controller=new AbortController();
    request=controller;
    posting=!!body;
    if(body){
      choice=null;problem='';render();
    }
    const timeout=setTimeout(()=>controller.abort(),3500);
    try{
      const options={signal:controller.signal,cache:'no-store',redirect:'error'};
      if(body){
        options.method='POST';
        options.headers={'Content-Type':'application/json','X-Studio-Request':'manual'};
        options.body=JSON.stringify({target:'bench',revision:status.revision,...body});
      }
      const response=await fetch('/api/manual',options);
      const data=await response.json();
      if(request!==controller||!panel.open)return;
      if(!response.ok){
        problem=data?.error||'请求被拒绝，请刷新状态';
        status=choice=null;
      }else if(!valid(data)){
        problem='联调状态异常，已锁定操作';
        status=choice=null;
      }else{
        if(choice&&choice.revision!==data.revision){
          choice=null;problem='联调状态已变化，请重新核对';
        }
        status=data;
      }
    }catch{
      if(request!==controller)return;
      status=choice=null;
      problem=body?'请求结果未知，请刷新状态核对。未自动重发。':'联调服务未连接，请从本机 Studio 打开并刷新。';
    }finally{
      clearTimeout(timeout);
      if(request===controller&&panel.open){
        request=null;posting=false;
        render();
        if(status||body)timer=setTimeout(()=>sync(),!status?250:status.phase==='idle'?1400:200);
      }
    }
  }
  function send(action,args={}){
    if(!panel.open||!status||posting)return;
    return sync({action,...args});
  }
  function bind(id,fn){
    const node=el(id);
    node.onclick=event=>{
      if(panel.open&&!node.disabled&&!node.hidden&&!posting&&!(event?.detail>1))return fn();
    };
  }
  for(const id of ['begin','reset','stop','end'])bind(id,()=>send(id));
  for(const [i,direction] of directions.entries())bind(direction,()=>{
    const amount=el(i<2?'mm':'bars'),speed=el(i<2?'long-speed':'lat-speed');
    if(!amount.reportValidity()||!speed.reportValidity())return;
    return send('chassis',{direction,amount:amount.valueAsNumber,speed:speed.valueAsNumber});
  });
  for(let joint=1;joint<=6;joint++)for(const [key,sign] of [['minus',-1],['plus',1]]){
    bind(key+joint,()=>send('arm',{joint,delta_deg:sign*Number(el('step').value)}));
  }
  for(const action of Object.keys(gun))bind(action,()=>{
    choice={action,revision:status.revision};problem='';render();
  });
  bind('accept',()=>{
    if(!choice||choice.revision!==status.revision)return;
    return send(choice.action,{operator_confirmed:true});
  });
  bind('cancel',()=>{choice=null;render()});
  bind('refresh',()=>{problem='';render();return sync()});
  panel.addEventListener('keydown',event=>{
    if(event.repeat&&(event.key==='Enter'||event.key===' '))event.preventDefault();
    if(event.key==='Escape'&&choice){event.preventDefault();choice=null;render()}
  });
  function leave(){
    clearTimeout(timer);request?.abort();
    request=status=choice=null;posting=false;problem='';
  }
  panel.addEventListener('close',()=>{if(!panel.open)leave()});
  el('close').onclick=()=>panel.close();
  window.addEventListener('pagehide',()=>panel.close());
  window.studioManual={open(){
    if(panel.open)return;
    leave();render();panel.showModal();
    return sync();
  }};
})();
