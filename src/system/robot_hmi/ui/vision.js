/* Inference is read-only. Only an explicit selection from the virtual wrist may start a simulation. */
'use strict';
window.studioVision = function studioVision(container, {
  capture,openDevices,notify,simStereo,simExecute,simCalibration,simCalibrate,
  simResults,simSelect,simClear,realSelect
}){
  // Only static markup. Model names and server messages are always text nodes.
  container.innerHTML = `
    <aside class="v-settings">
      <div class="section-title"><h1>视觉中心</h1><span id="gr-v-kind">目标检测</span></div>
      <div class="v-block">
        <div class="v-line"><h2 id="gr-v-modelTitle">模型管理</h2><strong id="gr-v-pipeline" hidden>RebarPose</strong>
          <button id="gr-v-import" class="v-link">
            <svg class="ic" viewBox="0 0 24 24"><path d="M12 16V3m-5 5 5-5 5 5M4 14v6h16v-6"/></svg>导入独立 YOLO
          </button>
          <input id="gr-v-modelFile" type="file" hidden accept=".onnx">
        </div>
        <div class="v-line">
          <select id="gr-v-model" aria-label="切换模型"></select>
          <button id="gr-v-delete" aria-label="删除所选模型" title="删除所选模型">
            <svg class="ic" viewBox="0 0 24 24"><path d="M3 6h18M9 6V3h6v3M6 6l1 15h10l1-15M10 10v7m4-7v7"/></svg>
          </button>
        </div>
        <div id="gr-v-components" hidden></div>
        <div>
          <div id="gr-v-meta"></div>
          <div class="v-line" id="gr-v-runtime" hidden>
            <small id="gr-v-idle"></small>
            <button id="gr-v-prepare" class="v-link" hidden title="预先加载四个 ONNX，减少首次识别等待时间">预加载</button>
            <button id="gr-v-release" class="v-link" disabled title="停止共享推理进程，保留模型文件、参数和当前结果">释放模型</button>
          </div>
        </div>
        <button id="gr-v-map" class="v-line"><span>类别映射</span><span id="gr-v-mapped"></span></button>
      </div>
      <div class="v-block" id="gr-v-parameters">
        <div class="v-line"><h2>推理参数</h2><button class="v-link" id="gr-v-save">应用参数</button></div>
        <label class="v-range">置信度<input id="gr-v-conf" type="range" min=".01" max="1" step=".01"><output for="gr-v-conf"></output></label>
        <label class="v-range">IoU 阈值<input id="gr-v-iou" type="range" min=".01" max="1" step=".01"><output for="gr-v-iou"></output></label>
      </div>
      <div class="v-block">
        <div class="v-line"><h2>图像来源</h2>
          <small id="gr-v-factory" hidden></small>
          <button id="gr-v-calibration" class="v-link" hidden>手眼标定</button>
        </div>
        <div class="v-line">
          <strong id="gr-v-camera" hidden>D435i 双目</strong>
          <select id="gr-v-source" aria-label="图像来源"></select>
          <button id="gr-v-choose">选择图片</button>
          <input id="gr-v-file" hidden type="file" accept="image/jpeg,image/png">
          <input id="gr-v-files" hidden type="file" multiple accept=".png,.json">
        </div>
        <small id="gr-v-about"></small>
        <div class="v-line" id="gr-v-teaching" hidden>
          <small id="gr-v-taught"></small>
          <button class="v-link" id="gr-v-record" disabled>记录当前绑扎姿态</button>
        </div>
        <div id="gr-v-readiness" role="status" hidden></div>
      </div>
      <div class="v-block" id="gr-v-detail" hidden>
        <div class="v-line"><h2 id="gr-v-detailTitle">二维交点</h2><small id="gr-v-detailMode">只读</small></div>
        <div id="gr-v-note"></div>
        <div id="gr-v-point" aria-live="polite"></div>
      </div>
      <div class="v-actions">
        <button id="gr-v-once" class="mainact"><svg class="ic" viewBox="0 0 24 24"><use href="#ic-fit"/></svg><span id="gr-v-action">单次识别</span></button>
        <button id="gr-v-continuous">连续识别</button>
      </div>
    </aside>
    <div class="v-work">
      <div class="v-line v-toolbar">
        <div class="switch">
          <button id="gr-v-original">原图</button>
          <button id="gr-v-depth" hidden title="查看与彩色图配准的伪彩深度图">深度图</button>
          <button id="gr-v-center" title="仅标出中心，点击查看编号">中心点</button>
          <button id="gr-v-result" title="在中心周围显示小角标">精简框</button>
          <button id="gr-v-full" title="显示模型原始范围、类别和置信度">完整框</button>
        </div>
        <button id="gr-v-clear">清除结果</button>
        <button id="gr-v-png">导出原图</button>
        <button id="gr-v-json">导出 JSON</button>
        <button id="gr-v-csv" hidden title="仅导出通过几何筛选的未绑扎点">位姿 CSV</button>
      </div>
      <div class="v-stage">
        <canvas id="gr-v-view" hidden aria-label="原图与识别标注"></canvas>
        <div id="gr-v-scale" hidden aria-hidden="true"></div>
        <div id="gr-v-empty"><svg class="ic" viewBox="0 0 24 24"><use href="#ic-camera"/></svg><span></span></div>
      </div>
      <div>
        <div class="v-line v-status">
          <span id="gr-v-info" role="status" aria-live="polite"></span>
          <button class="v-link" id="gr-v-reload" hidden>重新加载</button>
          <span id="gr-v-frame"></span>
        </div>
        <div id="gr-v-timing" hidden></div>
        <div class="v-line" id="gr-v-target" hidden>
          <strong id="gr-v-selection">仿真单点</strong>
          <span id="gr-v-location" aria-live="polite"></span>
          <button id="gr-v-execute" class="mainact" disabled>执行单点绑扎</button>
        </div>
      </div>
      <div class="v-line v-stats">
        <h2>检测目标 <b id="gr-v-total"></b></h2>
        <span data-state="unbound">未绑扎 <b id="gr-v-unbound"></b></span>
        <span data-state="bound">已绑扎 <b id="gr-v-bound"></b></span>
        <span data-state="unknown" id="gr-v-unmapped">待确认 <b id="gr-v-unknown"></b></span>
        <span id="gr-v-valid" hidden>有效位姿 <b id="gr-v-count"></b></span>
        <span id="gr-v-speed"></span>
      </div>
      <div class="v-table">
        <div class="v-row" id="gr-v-columns"></div>
        <div id="gr-v-rows"></div>
      </div>
    </div>
    <dialog id="gr-v-weight" aria-labelledby="gr-v-weightTitle">
      <div class="section-title"><h1 id="gr-v-weightTitle">管理权重</h1><span>RebarPose</span></div>
      <div class="v-block">
        <strong id="gr-v-weightName"></strong>
        <small id="gr-v-weightHash"></small>
        <small id="gr-v-weightContract"></small>
        <div class="v-line">
          <button id="gr-v-pickWeight">选择 ONNX 文件</button>
          <input id="gr-v-weightFile" type="file" hidden accept=".onnx">
          <button id="gr-v-resetWeight" class="v-link">恢复内置权重</button>
        </div>
        <div id="gr-v-weightHint" role="status"></div>
        <small class="v-scope">离线仿真和实机识别共用这组权重。确认后仅更新这一项，当前识别结果和选点将清空。请保留原文件。</small>
      </div>
      <div class="v-line v-footer">
        <button id="gr-v-cancelWeight">取消</button>
        <button id="gr-v-acceptWeight" class="mainact" disabled>确认替换</button>
      </div>
    </dialog>
    <dialog id="gr-v-recordDialog" aria-labelledby="gr-v-recordTitle" aria-describedby="gr-v-recordHint gr-v-recordScope">
      <div class="section-title"><h1 id="gr-v-recordTitle">记录当前绑扎姿态</h1><span>Base / Abc</span></div>
      <div class="v-block">
        <strong id="gr-v-recordHint"></strong>
        <div>请保持机械臂停稳。Studio 只读取 Abc 工具在 Base 下的朝向，记录过程不会移动机械臂。</div>
        <small class="v-scope" id="gr-v-recordScope">确认后会保存新的示教方向（R_taught），覆盖原方向并清空本页的识别结果和选点。手眼标定和工具偏移保持不变。</small>
        <small id="gr-v-recordWarning" role="status" hidden></small>
      </div>
      <div class="v-line v-footer">
        <button id="gr-v-cancelRecord" autofocus>取消</button>
        <button id="gr-v-confirmRecord" class="mainact" disabled>确认覆盖</button>
      </div>
    </dialog>
    <dialog id="gr-v-handeye" aria-labelledby="gr-v-handTitle">
      <div class="section-title"><h1 id="gr-v-handTitle">仿真手眼标定</h1><span>仅离线仿真</span></div>
      <div class="v-block">
        <strong id="gr-v-current"></strong>
        <small>输入从 RGB 光学坐标系到机械臂末端的刚体变换。平移量在最后一列。JSON 对象可附带 Base 下的 R_taught 示教旋转矩阵，默认使用仿真 HOME 的工具朝向。</small>
        <label class="v-line">矩阵方向
          <select id="gr-v-reference">
            <option value="T_F_C">T_F_C　RGB → 法兰</option>
            <option value="T_G_C">T_G_C　RGB → Abc 工具</option>
          </select>
        </label>
        <label class="v-line">平移单位
          <select id="gr-v-unit"><option value="mm">毫米 (mm)</option><option value="m">米 (m)</option></select>
        </label>
        <div class="v-line">
          <label for="gr-v-matrix">4 × 4 矩阵 · JSON</label>
          <input id="gr-v-matrixFile" type="file" accept=".json,.txt" hidden>
          <button id="gr-v-siteMatrix" class="v-link" hidden>载入本机矩阵</button>
          <button id="gr-v-readMatrix" class="v-link">从文件读取</button>
        </div>
        <textarea id="gr-v-matrix" rows="6" maxlength="65536" spellcheck="false" placeholder="粘贴四行四列的 JSON 数组，或读取文件"></textarea>
        <small id="gr-v-matrixInfo" role="status"></small>
      </div>
      <div class="v-line v-footer">
        <button id="gr-v-default" class="v-link">恢复仿真默认值</button>
        <button id="gr-v-dismiss">取消</button>
        <button id="gr-v-apply" class="mainact">应用标定</button>
      </div>
    </dialog>
    <dialog id="gr-v-modal" aria-labelledby="gr-v-modalTitle">
      <div class="section-title"><h1 id="gr-v-modalTitle">类别映射</h1><span id="gr-v-modalName"></span></div>
      <p id="gr-v-explain"></p>
      <div id="gr-v-classes"></div>
      <div class="v-line v-footer"><button id="gr-v-cancel">取消</button><button id="gr-v-confirm" class="mainact">确认映射</button></div>
    </dialog>`;

  const $=name=>container.querySelector('#gr-v-'+name);
  const add=(parent,tag,text)=>{
    const node=document.createElement(tag);
    node.textContent=text;
    parent.append(node);
    return node;
  };
  const option=(node,value,label)=>node.add(new Option(label,value));
  const press=(name,value)=>$(name).setAttribute('aria-pressed',String(value));
  const states={unknown:'待确认',bound:'已绑扎',unbound:'未绑扎',ignore:'忽略'};
  const colours={unknown:'#ffc64b',bound:'#30e3a7',unbound:'#ff5b55'};
  const sources={file:'本地图片',sim:'仿真相机',ros6:'D435i 双目',scene:'本地双目 · 6D'};
  const sceneFiles={'rgb.png':6144,'left_ir.png':1024,'right_ir.png':1024,'geometry.json':256};
  const decisions={TIED:'已绑扎',REJECTED:'已筛除',AVAILABLE:'位姿有效'};
  const canvas=$('view'),ctx=canvas.getContext('2d');
  const served=['http:','https:'].includes(location.protocol);
  const maxPixels=12000000;
  const wrist=()=>workspace==='ros';
  const source=()=>wrist()?'ros6':$('source').value;
  const rebar=()=>model?.kind==='rebarpose';
  const fieldStereo=()=>!!realSelect&&wrist()&&rebar();
  const simulated=()=>workspace==='sim'&&source()==='sim'&&rebar();
  const stereo=()=>simulated()||rebar()&&['ros6','scene'].includes(source());
  const number=i=>'P'+String(result?.detections[i]?.point_id??i+1).padStart(2,'0');
  const vector=(values,decimals=2)=>values.map(v=>v.toFixed(decimals)).join(',  ');
  const percent=v=>(v*100).toFixed(1)+'%';
  let active=false,busy='',controller=null,continuous=false,previewTimer,previewRequest;
  let loaded=false,prepared=false,statusTimer,statusRequest;
  let model=null,online=false,local=null,preview=null,result=null,selected=-1,annotate=false;
  let workspace='sim',scene=null,depth=false,site=null;
  let simFrame=null,wristState=null,reviewExpired=false,taughtRevision;
  function blocked(){
    if(!online)return '等待视觉服务';
    if(!rebar())return '双目解算需要 RebarPose，请检查模型安装';
    if(site&&!site.ready)return site.reason||'现场标定待核验';
    if(wristState?.factory==='pending')return wristState.reason||'连接 D435i 后自动核对出厂参数';
    if(wristState?.ready!==true)return wristState?.reason||'等待六维采集状态';
    return '';
  }
  function updateWrist(state){
    wristState=state;
    if(!wrist())return;
    // Keep the revision across temporary status outages and 409 conflict refreshes.
    const next=state?.taught?.revision;
    if(next!=null){
      const changed=taughtRevision!=null&&next!==taughtRevision;
      taughtRevision=next;
      if(changed&&result)resetResults();
    }
    if(result&&blocked())reviewExpired=true;
  }
  let revision='',editing=null;
  const weight=$('weight');
  const simProgress='正在用睿尔曼 SDK 检查仿真路径…';
  const markerModes=['center','result','full'];
  let markerMode='center';
  const config=()=>({conf:$('conf').valueAsNumber,iou:$('iou').valueAsNumber});
  const changed=()=>model&&!rebar()&&Object.entries(config()).some(([key,val])=>val!==model[key]);

  function info(message,error=false){
    $('info').textContent=message;
    $('info').title=message;
    $('info').classList.toggle('v-error',error);
    notify(message);
  }
  const recordDialog=$('recordDialog');
  let recordRevision;
  function canRecord(){
    return active&&wrist()&&rebar()&&online&&!busy&&wristState?.taught?.ready===true;
  }
  function teachingStatus(){
    const taught=wristState?.taught;
    const factory=wristState?.factory;
    $('factory').hidden=!wrist()||!factory;
    $('factory').textContent=({pending:'连接后自动核对出厂参数',matched:'出厂参数已匹配',
      fixed:'使用固定相机参数',unconfigured:'相机参数未配置'})[factory]||'';
    $('teaching').hidden=!wrist()||!taught;
    const source=({imported:'已导入',recorded:'已记录',configured:'已配置'})[taught?.source];
    $('taught').textContent='示教方向 · '+(taught?.configured?(source||'已配置'):'未设置');
    $('taught').title=taught?.source==='imported'?'已沿用原算法的 R_taught，无需重复记录':'Base 下的 Abc 工具朝向';
    $('record').disabled=!canRecord();
    $('record').title=taught?.reason||'可选操作，仅在需要更换示教方向时记录';
    $('confirmRecord').disabled=!canRecord();
    if(recordDialog.open){
      $('recordWarning').hidden=canRecord();
      $('recordWarning').textContent=taught?.reason||'请等待机械臂就绪';
    }
  }
  function controls(){
    const pending=!!busy;
    const disabled=pending||!model||!online;
    const file=source()==='file';
    const fromScene=source()==='scene';
    const ready=!disabled&&(!file||!!local)&&(!fromScene||!!scene);
    const fixed=rebar();
    for(const key of ['conf','iou']){
      const r=$(key);
      r.style.setProperty('--progress',(r.valueAsNumber*100)+'%');
      r.nextElementSibling.textContent=r.valueAsNumber.toFixed(2);
      r.disabled=disabled||fixed;
    }
    $('model').disabled=wrist()||pending||!online||!$('model').options.length;
    $('import').disabled=wrist()||pending||!online;
    for(const row of $('components').children)row.disabled=disabled||!revision||workspace!=='sim';
    $('release').disabled=disabled||continuous||!loaded;
    $('prepare').hidden=!fixed||!revision;
    $('prepare').disabled=disabled||prepared;
    $('prepare').textContent=prepared?'已预加载':'预加载';
    $('delete').disabled=fixed||pending||!online||!$('model').value;
    $('save').disabled=disabled||!changed();
    $('map').disabled=disabled||fixed;
    const field=wrist()&&site;
    const reason=wrist()?blocked():'';
    $('once').disabled=!ready||!!reason;
    $('once').title=reason;
    teachingStatus();
    $('readiness').hidden=!wrist();
    if(wrist()){
      const status=$('readiness');
      const label=reason||'可采集 · 请保持机械臂和底盘静止';
      if(status.textContent!==label)status.textContent=label;
      status.title=wristState?.issues?.join('\n')||label;
      status.classList.toggle('v-ready',!reason);
    }
    $('action').textContent=stereo()?'单次识别与位姿解算':'单次识别';
    $('continuous').disabled=wrist()||fixed||(!continuous&&(!ready||file));
    $('continuous').textContent=continuous?'停止识别':'连续识别';
    $('continuous').classList.toggle('v-stop',continuous);
    $('source').disabled=wrist()||pending;
    $('choose').disabled=pending;
    $('choose').textContent=fromScene?'选择文件':file?'选择图片':wrist()?'连接设备':'刷新画面';
    $('about').textContent=fromScene?(scene?'采集文件已就绪 · 4 / 4':'同一帧的 RGB、左右红外及 geometry.json'):
      field?site.reference+' · '+(site.reference==='T_F_C'?'相机 → 法兰':'相机 → Abc')+
        (site.ready?' · 已载入':' · 待核验'):
      wrist()?'彩色图 + 左右红外图 + 机械臂位姿':
      file?(local?.name||(fixed?'1280 × 720 · PNG 或 JPEG · ≤ 12 MiB':'支持 PNG、JPEG，最大 12 MiB')):
      simulated()?'双目 6D · '+(simCalibration?.()||'仿真手眼标定'):
      source()==='sim'?(model?'二维检测 · 无 6D 位姿，无法执行绑扎':'腕部仿真相机'):'仅取当前彩色帧，不控制实机运动';
    $('about').title=$('about').textContent;
    $('calibration').hidden=!simulated()||!simCalibrate;
    $('calibration').disabled=pending;
    $('target').hidden=!simulated()&&!fieldStereo();
    $('execute').disabled=disabled||!(canExecute()||canSelectField());
    $('execute').textContent=fieldStereo()?'带回单点绑扎复核':busy===simProgress?'检查路径中…':'执行单点绑扎';
    for(const key of markerModes){
      $(key).disabled=!result;
      press(key,!depth&&annotate&&markerMode===key);
    }
    $('depth').hidden=$('csv').hidden=!stereo();
    $('depth').disabled=!result?.depthMap;
    $('csv').disabled=!result?.detections.some(d=>d.decision==='AVAILABLE');
    press('depth',depth);
    $('clear').disabled=!result||pending;
    $('png').disabled=canvas.hidden||continuous;
    $('json').disabled=!result||continuous;
    $('png').textContent=depth?'深度 PNG':annotate?'导出标注图':'导出原图';
    $('png').title=depth?'导出 16 位深度图，单位 mm':'';
    $('reload').hidden=online||pending||!served;
    press('original',!annotate&&!depth);
  }

  // Each new workspace visit invalidates any pending uploads or inference.
  function cancel(){
    stopStatus();
    controller?.abort();
    controller=null;
    continuous=false;
    busy='';
  }
  async function run(label,work,timed=false){
    if(busy||!active)return;
    stopStatus();
    controller=new AbortController();
    const signal=controller.signal;
    busy=label;
    info(label);controls();
    const start=Date.now();
    let clock;
    function elapsed(){
      if(signal.aborted)return;
      $('info').textContent=label+' 已用 '+Math.floor((Date.now()-start)/1000)+' 秒';
      clock=setTimeout(elapsed,1000);
    }
    if(timed)elapsed();
    try{await work(signal)}
    catch(e){if(!signal.aborted)info(e.message||'操作失败，请重试',true)}
    finally{
      clearTimeout(clock);
      if(!signal.aborted){
        busy='';controller=null;continuous=false;controls();scheduleStatus();
      }
    }
  }
  async function request(path,signal,body,type='application/json'){
    const headers={'X-Studio-Request':'vision'};
    const options={cache:'no-store',signal,headers};
    if(body!==undefined){
      options.method='POST';
      headers['Content-Type']=type;
      options.body=type==='application/json'&&typeof body!=='string'?JSON.stringify(body):body;
    }
    const response=await fetch('/api/vision'+path,options).catch(()=>{
      throw Error('无法访问视觉服务，请检查 Studio 后端');
    });
    const data=await response.json().catch(()=>{throw Error('视觉服务没有返回有效响应')});
    if(signal.aborted)throw Error('已取消');
    if(!response.ok){
      if(response.status===409&&path&&revision&&rebar()){
        // A busy worker and a changed bundle both return 409. Only invalidate a stale selection.
        const current=await request('',signal).catch(()=>null);
        if(!signal.aborted&&(current?.active!==model.id||current?.revision!==revision)){
          online=false;loaded=false;resetResults(false);
        }
      }
      throw Error(data.error||'视觉服务请求失败');
    }
    if(path===''||path==='/taught'){
      site=data.handeye||null;
      updateWrist(data.wrist||null);
    }
    return data;
  }
  // A server session is shared by tabs. Never repopulate the form on a status read.
  function stopStatus(){
    clearTimeout(statusTimer);
    statusRequest?.abort();
    statusRequest=null;
  }
  function scheduleStatus(){
    if(active&&served&&online&&!busy&&!document.hidden)statusTimer=setTimeout(readStatus,wrist()?1500:10000);
  }
  function runtime(data){
    loaded=!!model&&data.loaded===true;
    prepared=loaded&&data.prepared===true;
    $('runtime').hidden=!model||typeof data.loaded!=='boolean';
    const seconds=data.idle_timeout_s;
    const duration=seconds%60===0?seconds/60+' 分钟':seconds+' 秒';
    $('idle').textContent=rebar()&&revision?(seconds>0?'空闲 '+duration+' 自动释放':'按需加载'):
      (seconds>0?'闲置 '+duration+' 自动释放，':'')+'识别时自动加载';
    showDevice();
  }
  async function readStatus(){
    stopStatus();
    if(!active||!served||!online||busy||document.hidden)return;
    const before=wrist()?blocked():'';
    const previousTaught=taughtRevision;
    const req=statusRequest=new AbortController();
    const timer=setTimeout(()=>req.abort(),4000);
    try{
      const data=await request('',req.signal);
      if(statusRequest!==req)return;
      const changedPose=wrist()&&previousTaught!=null&&previousTaught!==taughtRevision;
      if(recordDialog.open&&(changedPose||data.error||data.active!==model?.id))recordDialog.close();
      if(rebar()&&revision&&data.revision!==revision){
        closeWeight();
        populate(data);
        info('其他窗口已更新权重，已刷新模型并清空旧结果，请重新识别',true);
      }else if(data.error||data.active!==(model?.id??null)){
        closeWeight();
        online=false;loaded=false;
        discardSimulation();
        info(data.error||'其他窗口已切换模型。请先导出所需结果，再重新加载',true);
        showDevice();
      }else{
        const current=data.models.find(m=>m.id===model?.id);
        if(current)Object.assign(model,{device:current.device,fallback_reason:current.fallback_reason});
        runtime(data);
        if(changedPose){
          info('示教方向已在其他页面更新，请重新识别');
        }else if(wrist()&&before!==blocked()){
          if(!result)sourceHint();
          else if(reviewExpired)info('采集状态已变化，本帧仅供查看，请重新识别',true);
        }
      }
      controls();
    }catch{
      if(statusRequest===req){
        loaded=null;
        if(wrist()){
          updateWrist({ready:false,reason:'无法获取采集状态，正在重试'});
          info(wristState.reason,true);
        }
        showDevice();controls();
      }
    }finally{
      clearTimeout(timer);
      if(statusRequest===req){statusRequest=null;scheduleStatus()}
    }
  }
  document.addEventListener('visibilitychange',readStatus);
  function showDevice(){
    const meta=$('meta');
    meta.title='';
    meta.classList.toggle('v-loaded',!!loaded&&online);
    if(!model){
      meta.textContent=wrist()?'等待 RebarPose 模型':'YOLO Detect · 单文件 ONNX，最大 200 MiB';
      return;
    }
    const {device,fallback_reason:reason}=model;
    let label='推理设备未知';
    if(!online||loaded===null)label='状态未知';
    else if(!loaded)label='未加载';
    else if(device==='cuda')label='GPU · CUDA';
    else if(device==='cpu'){
      if(typeof reason==='string')meta.title=reason.trim();
      label=meta.title?'CPU（已回退）':'CPU';
    }else if(!device||device==='auto')label='已加载 · 自动选择';
    const count=$('components').children.length;
    const description=rebar()?(count?count+' 个 ONNX · 共用权重':'内置 4 个 ONNX · 固定参数'):
      model.width+' × '+model.height+' · '+model.names.length+' 类';
    meta.textContent=description+' · '+label;
  }
  function populate(data,initializing=false){
    online=!data.error;
    const previous=model;
    model=data.models.find(m=>m.id===data.active&&(!wrist()||m.kind==='rebarpose'))||null;
    $('modelTitle').textContent=wrist()?'识别模型':'模型管理';
    $('pipeline').hidden=$('camera').hidden=!wrist();
    $('model').hidden=$('import').hidden=$('source').hidden=wrist();
    revision=data.revision||'';
    renderComponents(rebar()?data.components||[]:[]);
    if(initializing||previous?.id!==model?.id||!$('source').options.length){
      const keys=wrist()?['ros6']:rebar()?['sim','scene','file']:['sim','file'];
      $('source').replaceChildren();
      for(const key of keys)option($('source'),key,key==='sim'&&rebar()?'仿真相机 · 双目 6D':sources[key]);
      local=scene=null;
    }
    for(const key of ['delete','map','parameters','continuous'])$(key).hidden=wrist()||rebar();
    $('detail').hidden=!rebar();
    $('kind').textContent=rebar()?'钢筋交点':'目标检测';
    $('import').title='导入单文件 YOLO Detect 模型';
    $('model').replaceChildren();
    if(!model)option($('model'),'',data.models.length?'选择模型以加载':'请导入 ONNX 模型');
    for(const m of data.models)option($('model'),m.id,m.name);
    $('model').value=model?.id||'';
    $('model').title=model?.name||'';
    $('conf').value=model?.conf??.5;
    $('iou').value=model?.iou??.45;
    $('mapped').textContent=model?(model.confirmed?'已确认  ›':'待设置  ›'):'未设置  ›';
    runtime(data);
    resetResults(!initializing);
    if(initializing)return;
    if(data.error)info(data.error,true);
    else if(wrist())sourceHint();
    else if(!model)info('导入兼容的 ONNX 检测模型后开始识别');
    else if(rebar())sourceHint();
    else info(model.confirmed?'模型已就绪':'可直接检测。请先确认类别映射再判断绑扎状态。');
  }
  function refresh(preferBuiltin=false){
    preferBuiltin=preferBuiltin||wrist();
    return run('读取模型列表…',async signal=>{
      online=false;
      discardSimulation();
      let data=await request('',signal);
      if(preferBuiltin&&!data.error){
        const builtin=data.models.find(m=>m.kind==='rebarpose');
        if(builtin&&builtin.id!==data.active){
          try{
            data=await request('/model',signal,{action:'activate',id:builtin.id});
          }catch(error){
            if(signal.aborted)return;
            populate(data);
            return info('无法启用 RebarPose · '+error.message,true);
          }
        }
      }
      populate(data);
      if(preferBuiltin&&!wrist()&&!data.error&&!rebar())info('未能启用内置 RebarPose，请检查四模型组件。当前模型无法执行视觉绑扎。',true);
    });
  }
  const sizeLabel=bytes=>bytes>=1048576?(bytes/1048576).toFixed(1)+' MiB':Math.ceil(bytes/1024)+' KiB';
  function renderComponents(components){
    const list=$('components'),editable=workspace==='sim'&&!!revision;
    list.replaceChildren();
    list.hidden=!components.length;
    container.classList.toggle('v-components',!list.hidden);
    for(const c of components){
      const row=add(list,'button','');
      row.id='gr-v-component-'+c.key;
      row.title=c.label+' · '+c.name+' · '+(c.custom?'自定义':'内置')+(editable?' · 点击替换或恢复':' · 仅离线仿真可修改');
      row.setAttribute('aria-label',row.title);
      row.title+='\n'+c.contract;
      row.classList.toggle('v-custom',!!c.custom);
      add(row,'span',c.label);
      add(row,'span',c.name);
      add(row,'span',editable?(c.custom?'管理':'替换'):(c.custom?'自定义':'内置'));
      row.onclick=()=>{
        if(!active||busy||!online||!editable||workspace!=='sim')return;
        editing={component:c,revision};
        $('weightTitle').textContent=c.label;
        $('weightName').textContent=(c.custom?'自定义':'内置')+' · '+c.name+' · '+sizeLabel(c.size);
        $('weightHash').textContent=c.sha256?'SHA-256 '+c.sha256:'';
        $('weightContract').textContent=c.contract+' · 最大 '+sizeLabel(c.max_bytes);
        $('resetWeight').disabled=!c.custom;
        $('weightHint').textContent='请选择与此用途和输入输出格式匹配的单个权重。';
        $('acceptWeight').textContent='确认替换';
        $('acceptWeight').disabled=true;
        weight.showModal();
      };
    }
  }
  function closeWeight(){
    if(weight.open)weight.close();
    editing=null;
  }
  weight.oncancel=()=>{editing=null};
  $('cancelWeight').onclick=closeWeight;
  $('pickWeight').onclick=()=>$('weightFile').click();
  $('weightFile').onchange=event=>{
    const file=event.target.files[0];
    event.target.value='';
    if(!editing||!file)return;
    const c=editing.component;
    const valid=/\.onnx$/i.test(file.name)&&file.size>0&&file.size<=c.max_bytes;
    editing.file=valid?file:null;
    editing.reset=false;
    $('weightHint').textContent=valid?'将替换为 '+file.name+' · '+sizeLabel(file.size):
      '请选择非空 .onnx 文件，大小不超过 '+sizeLabel(c.max_bytes);
    $('acceptWeight').textContent='确认替换';
    $('acceptWeight').disabled=!valid;
  };
  $('resetWeight').onclick=()=>{
    if(!editing?.component.custom)return;
    editing.reset=true;editing.file=null;
    $('weightHint').textContent='将删除此项自定义权重并恢复内置版本。';
    $('acceptWeight').textContent='确认恢复';
    $('acceptWeight').disabled=false;
  };
  $('acceptWeight').onclick=()=>{
    if(!editing||!active||busy||!online||workspace!=='sim'||!rebar())return;
    const {component:c,file,reset}=editing;
    if((!file&&!reset)||editing.revision!==revision)return;
    closeWeight();
    return run(reset?'正在恢复内置权重…':'正在上传并校验 '+sizeLabel(file.size)+'，请保持页面打开…',async signal=>{
      stopPreview();resetResults(false);
      const key=c.key;
      try{
        // Send the native File directly. Even the stereo model requires no JS buffer.
        const data=reset?await request('/component',signal,{action:'reset',key,revision}):
          await request('/component?key='+encodeURIComponent(key)+'&revision='+encodeURIComponent(revision)+
            '&name='+encodeURIComponent(file.name),signal,file,'application/octet-stream');
        populate(data);
        if(!data.error)info(c.label+(reset?'已恢复':'已替换')+' · 仿真和实机识别同步生效，请重新识别');
      }catch(error){
        if(!signal.aborted){
          try{populate(await request('',signal))}
          catch{online=false;loaded=false;showDevice()}
        }
        throw error;
      }
    },true);
  };
  function changeModel(action,parameters={}){
    const id=$('model').value;
    return run('正在更新模型…',async signal=>{
      discardSimulation();
      try{populate(await request('/model',signal,{action,id,...parameters}))}
      catch(e){
        if(!signal.aborted)$('model').value=model?.id||'';
        throw e;
      }
    });
  }
  function configure(mapping=model.mapping,confirmed=model.confirmed){
    return changeModel('configure',{...config(),target:'auto',mapping,confirmed});
  }
  $('reload').onclick=()=>refresh();
  $('prepare').onclick=()=>{
    if(!rebar()||!revision||busy||!online||prepared)return;
    return run('正在预加载四个权重…',async signal=>{
      const data=await request('/model',signal,{action:'prepare',id:model.id,revision});
      if(data.error||data.active!==model.id||data.revision!==revision){
        populate(data);
        return info(data.error||'模型已变化，请重新识别',true);
      }
      Object.assign(model,data.models.find(m=>m.id===data.active));
      runtime(data);
      info(prepared?'四个权重已预加载 · '+$('idle').textContent:'尚未完成预加载，请检查服务状态',!prepared);
    },true);
  };
  $('release').onclick=()=>{
    if(!model||!online||!loaded||busy||continuous)return;
    return run('正在释放模型…',async signal=>{
      const data=await request('/model',signal,{action:'release',id:model.id});
      if(rebar()&&revision&&revision!==data.revision){
        populate(data);
        return info('权重已变化，请重新识别',true);
      }
      if(data.active!==model.id||data.loaded!==false)throw Error('模型状态已变化，请重新加载');
      runtime(data);
      info('模型已释放，下一次识别会自动加载'+(result?'。本次结果仍可导出':''));
    });
  };
  $('model').onchange=()=>{
    if(!wrist()&&$('model').value)changeModel('activate');
  };
  $('import').onclick=()=>{if(!wrist())$('modelFile').click()};
  $('modelFile').onchange=event=>{
    const file=event.target.files[0];
    event.target.value='';
    if(wrist()||!file)return;
    if(!/\.onnx$/i.test(file.name)||!file.size||file.size>200*1024*1024){
      return info('请选择单个有效的 .onnx 模型，大小不超过 200 MiB',true);
    }
    run('正在导入并检查模型…',async signal=>{
      discardSimulation();
      populate(await request('/import?name='+encodeURIComponent(file.name),signal,file,'application/octet-stream'));
    });
  };
  $('save').onclick=()=>configure();
  for(const key of ['conf','iou'])$(key).oninput=()=>{
    controls();info(changed()?'请应用新参数，或直接识别以保存参数。':'参数已同步');
  };

  function modal(removing){
    $('modalTitle').textContent=removing?'删除模型':'类别映射';
    $('modalName').textContent=model.name;
    $('confirm').textContent=removing?'确认删除':'确认映射';
    $('confirm').classList.toggle('v-stop',removing);
    $('explain').textContent=removing?'将删除此模型及其配置，原始文件不受影响。':
      '按训练时的类别顺序核对。暂不确定的类别可保留为「待确认」。';
    const box=$('classes');
    box.replaceChildren();
    box.hidden=removing;
    if(!removing)model.names.forEach((name,index)=>{
      const row=add(box,'label','');
      add(row,'span',index+'  ·  '+name);
      const select=add(row,'select','');
      for(const [value,title] of Object.entries(states))option(select,value,title);
      select.value=model.mapping[index]||'unknown';
    });
    $('confirm').onclick=()=>{
      $('modal').close();
      if(removing)changeModel('delete');
      else configure(Array.from(box.querySelectorAll('select'),v=>v.value),true);
    };
    $('modal').showModal();
    $('cancel').focus();
  }
  $('map').onclick=()=>modal(false);
  $('delete').onclick=()=>modal(true);
  $('cancel').onclick=()=>$('modal').close();

  $('record').onclick=()=>{
    if(!canRecord()||recordDialog.open)return;
    const taught=wristState.taught;
    recordRevision=taught.revision;
    $('recordHint').textContent=taught.source==='imported'?'已沿用导入的示教方向，无需重复记录。':
      taught.configured?'已设置示教方向。确认使用当前朝向替换吗？':'确认使用当前朝向作为绑扎方向吗？';
    $('confirmRecord').textContent=taught.configured?'确认覆盖':'确认记录';
    $('recordWarning').hidden=true;
    recordDialog.showModal();
  };
  $('cancelRecord').onclick=()=>recordDialog.close();
  $('confirmRecord').onclick=()=>{
    if(!recordDialog.open||!canRecord())return;
    recordDialog.close();
    if(recordRevision!==wristState.taught.revision)return info('示教方向已变化，请重新确认',true);
    return run('正在读取当前工具朝向…',async signal=>{
      // The server may have saved the change even when its reply is lost.
      if(result)resetResults();
      const data=await request('/taught',signal,{action:'record',revision:recordRevision});
      populate(data);
      if(!data.error&&data.wrist?.taught?.configured&&data.wrist.taught.source==='recorded'){
        info('已记录绑扎姿态，请重新识别');
      }else if(!data.error)info('未能确认新的示教方向，请刷新后核对',true);
    });
  };

  const handeye=$('handeye');
  let matrixRead=0;
  $('calibration').onclick=()=>{
    if(!active||!simulated()||!simCalibrate||busy)return;
    matrixRead++;
    $('siteMatrix').hidden=!site;
    $('current').textContent='当前使用 '+(simCalibration?.()||'仿真手眼标定');
    $('matrix').value='';
    $('matrixInfo').textContent='请读取 T_F_C 或 T_G_C 文件，或粘贴矩阵。样例中单帧 T_B_C 不能作为手眼矩阵。';
    handeye.showModal();
  };
  $('dismiss').onclick=()=>handeye.close();
  $('siteMatrix').onclick=()=>{
    if(!active||!simulated()||!handeye.open||!site||busy)return;
    matrixRead++;
    $('reference').value=site.reference;
    $('unit').value=site.unit;
    $('matrix').value=JSON.stringify({[site.reference]:site.matrix,unit:site.unit});
    $('matrixInfo').textContent='本机 '+site.reference+' · 米。'+
      (site.ready?'':'现场标定待核验。')+'应用仅影响当前仿真。';
  };
  $('readMatrix').onclick=()=>$('matrixFile').click();
  $('matrix').oninput=()=>{matrixRead++;$('matrixInfo').textContent='应用后请重新识别。'};
  $('matrixFile').onchange=async event=>{
    const file=event.target.files[0];
    event.target.value='';
    if(!file||!handeye.open)return;
    const read=++matrixRead;
    $('matrix').value='';
    if(!file.size||file.size>65536){
      $('matrixInfo').textContent='请选择不超过 64 KiB 的非空矩阵文件。';return;
    }
    try{
      const text=await file.text();
      if(read!==matrixRead||!handeye.open)return;
      $('matrix').value=text;
      $('matrixInfo').textContent='已读取 '+file.name+'，请核对矩阵方向及单位。';
    }catch{
      if(read===matrixRead)$('matrixInfo').textContent='无法读取矩阵文件。';
    }
  };
  function calibrate(reset){
    if(!active||!simulated()||!simCalibrate||busy||!handeye.open)return;
    const text=reset?'':$('matrix').value.trim();
    if(!reset&&!text){$('matrixInfo').textContent='请先粘贴或读取标定矩阵。';return}
    const error=simCalibrate(text,$('reference').value,$('unit').value);
    if(error){$('matrixInfo').textContent=error;return}
    handeye.close();
    resetResults();
    info('手眼标定已更新，请重新识别');
  }
  $('apply').onclick=()=>calibrate(false);
  $('default').onclick=()=>calibrate(true);

  // The response image and detection list travel together. Never put a previous
  // result on the latest camera frame. Decode via blob URLs for Studio's CSP.
  async function decode(blob){
    const url=URL.createObjectURL(blob);
    const image=new Image();
    try{
      image.src=url;
      await image.decode();
    }catch{
      throw Error('图像解码失败，请检查文件格式');
    }finally{URL.revokeObjectURL(url)}
    if(!image.width||!image.height||image.width*image.height>maxPixels){
      throw Error('图片尺寸无效，请选择 1200 万像素以内的图片');
    }
    return image;
  }
  function fromDataURL(data){
    const match=/^data:(image\/(?:png|jpeg));base64,/.exec(data);
    if(!match)throw Error('识别响应缺少对应的原始帧');
    const binary=atob(data.slice(match[0].length));
    const bytes=new Uint8Array(binary.length);
    for(let i=0;i<bytes.length;i++)bytes[i]=binary.charCodeAt(i);
    return new Blob([bytes],{type:match[1]});
  }
  function simulation(){
    const frame=capture(simulated());
    if(!frame?.image)throw Error('仿真相机暂无图像');
    const raw=document.createElement('canvas');
    raw.width=frame.image.width;
    raw.height=frame.image.height;
    raw.getContext('2d').putImageData(frame.image,0,0);
    return raw;
  }
  function png(raw){
    return new Promise((resolve,reject)=>{
      raw.toBlob(file=>file?resolve(file):reject(Error('保存图像失败')),'image/png');
    });
  }
  function stopPreview(){
    clearTimeout(previewTimer);
    previewRequest?.abort();
    previewRequest=null;
  }
  async function startPreview(){
    stopPreview();
    if(!active||result)return;
    if(!wrist()){
      try{
        preview=source()==='scene'?scene?.image:source()==='file'?local?.image:simulation();
      }catch{preview=null}
      draw();
      return;
    }
    if(!served){draw();return}
    const request=new AbortController();
    previewRequest=request;
    const timeout=setTimeout(()=>request.abort(),1800);
    let next=null,seq;
    try{
      const response=await fetch('/api/frame.jpg',{cache:'no-store',signal:request.signal});
      if(response.ok){
        seq=response.headers.get('X-Frame-Seq');
        const blob=await response.blob();
        if(blob.type==='image/jpeg')next=await decode(blob);
      }
    }catch{/* Missing or stale ROS frames clear the preview below. */}
    finally{clearTimeout(timeout)}
    if(previewRequest!==request||!active||result)return;
    preview=request.signal.aborted?null:next;
    draw(seq);
    previewTimer=setTimeout(startPreview,preview?200:800);
  }
  function discardSimulation(){
    if(!simFrame)return;
    simFrame=null;
    simClear?.();
  }
  function resetResults(previewSource=true){
    discardSimulation();
    preview=null;result=null;selected=-1;annotate=depth=reviewExpired=false;
    showDevice();table();draw();
    if(previewSource)startPreview();
  }
  function sourceHint(){
    if(simulated())return info('单次识别会同步采集仿真 RGB、左右红外图与当前位姿，由 RebarPose 计算深度和六维位姿');
    if(source()==='sim'&&model)return info('当前模型仅做二维检测。需要 6D 位姿和单点绑扎时请选择 RebarPose。');
    if(source()==='scene')return info('同时选择 rgb.png、left_ir.png、right_ir.png 和 geometry.json');
    if(wrist())return info(blocked()||'同步采集彩色图、左右红外图和机械臂位姿，计算 Base 下的六维位姿',!!blocked());
    if(source()==='file')return info(rebar()?'请选择 1280 × 720 的彩色图':'选择本地 PNG 或 JPEG 文件');
  }
  $('source').onchange=()=>{
    if(wrist())return;
    if(busy){cancel();scheduleStatus()}
    scene=local=null;
    resetResults();
    sourceHint();
  };
  $('choose').onclick=()=>{
    if(source()==='scene')$('files').click();
    else if(source()==='file')$('file').click();
    else if(wrist())openDevices();
    else{resetResults();info('仿真相机画面已更新')}
  };
  $('file').onchange=event=>{
    const file=event.target.files[0];
    event.target.value='';
    if(!file||source()!=='file')return;
    run('正在读取本地图片…',async signal=>{
      local=preview=null;
      resetResults();
      if(!file.size||file.size>12*1024*1024||!['image/jpeg','image/png'].includes(file.type)){
        throw Error('请选择 12 MiB 以内的 JPG 或 PNG 图片');
      }
      const image=await decode(file);
      if(signal.aborted)return;
      if(rebar()&&(image.width!==1280||image.height!==720)){
        throw Error('RebarPose 需要 1280 × 720 原图，当前为 '+image.width+' × '+image.height);
      }
      local={file,name:file.name,image};
      preview=image;draw();
      info(model?'本地图片已就绪':'请先导入 ONNX 检测模型');
    });
  };

  function encode(file){
    return new Promise((resolve,reject)=>{
      const reader=new FileReader();
      reader.onerror=()=>reject(Error('文件读取失败，请重新选择'));
      reader.onload=()=>resolve(reader.result.split(',')[1]);
      reader.readAsDataURL(file);
    });
  }
  $('files').onchange=event=>{
    const files=Array.from(event.target.files);
    event.target.value='';
    if(!files.length||source()!=='scene')return;
    run('检查双目采集文件…',async signal=>{
      scene=null;resetResults();
      const input=new Map(files.map(f=>[f.name,f]));
      const names=Object.keys(sceneFiles);
      if(files.length!==names.length||names.some(n=>!input.has(n))){
        throw Error('请一次选中 rgb.png、left_ir.png、right_ir.png 和 geometry.json');
      }
      for(const name of names){
        const file=input.get(name);
        if(!file.size||file.size>sceneFiles[name]*1024){
          throw Error(name+' 不能为空，且不能超过 '+sceneFiles[name]+' KiB');
        }
      }
      const [rgb,left,right]=await Promise.all(names.slice(0,3).map(n=>decode(input.get(n))));
      if(signal.aborted)return;
      if(rgb.width!==1280||rgb.height!==720||[left,right].some(ir=>ir.width!==640||ir.height!==480)){
        throw Error('需要彩色图 1280 × 720，左右红外图各 640 × 480');
      }
      const body={};
      for(const name of names){
        body[name]=await encode(input.get(name));
        if(signal.aborted)return;
      }
      scene={body,image:rgb};
      preview=rgb;draw();
      info('已读取四个文件。请确认来自同一次采集并使用对应标定。');
    });
  };

  // Both the canvas and the exported coordinates stay in the original pixel grid.
  function box(context,item,index,highlight){
    const {width,height}=context.canvas;
    const [x1,y1,x2,y2]=item.box;
    const [x,y]=item.center;
    const unit=Math.max(.85,Math.max(width,height)/720);
    const colour=colours[item.state]||colours.unknown;
    const full=markerMode==='full';
    const font=(full?12:11)*unit;
    context.save();
    context.strokeStyle=colour;
    context.fillStyle=colour;
    context.lineWidth=unit*(highlight?2:1.5);
    if(full){
      context.strokeRect(x1,y1,x2-x1,y2-y1);
    }else if(markerMode==='result'){
      // These corners are a reticle only. Do not resize the predicted box.
      const r=8*unit;
      context.beginPath();
      for(const dx of [-r,r])for(const dy of [-r,r]){
        context.moveTo(x+dx/2,y+dy);
        context.lineTo(x+dx,y+dy);
        context.lineTo(x+dx,y+dy/2);
      }
      context.stroke();
    }
    context.beginPath();context.arc(x,y,3.25*unit,0,2*Math.PI);
    context.fill();context.strokeStyle='#101c29';context.lineWidth=unit;context.stroke();
    if(!full&&!highlight){context.restore();return}
    if(highlight){
      context.beginPath();context.arc(x,y,6*unit,0,2*Math.PI);
      context.strokeStyle=colour;context.lineWidth=1.5*unit;context.stroke();
    }
    context.font='600 '+font+'px system-ui, sans-serif';
    const label=full?number(index)+'  '+item.label+'  '+percent(item.score):number(index);
    const w=Math.min(context.measureText(label).width+10*unit,width*.75);
    const h=font+5*unit;
    const left=Math.max(0,Math.min(full?x1:x-w/2,width-w));
    const above=(full?y1:y-10*unit)-h;
    const top=Math.max(0,Math.min(above>=0?above:full?y1:y+10*unit,height-h));
    context.fillStyle='#101f37ed';context.fillRect(left,top,w,h);
    context.fillStyle=colour;context.textBaseline='middle';
    context.fillText(label,left+5*unit,top+h/2,Math.max(1,w-10*unit));
    context.restore();
  }
  function render(context,raw,highlight=-1){
    context.canvas.width=raw.width;
    context.canvas.height=raw.height;
    context.drawImage(raw,0,0);
    if(annotate&&result){
      result.detections.forEach((d,i)=>{if(i!==highlight)box(context,d,i,false)});
      if(highlight>=0)box(context,result.detections[highlight],highlight,true);
    }
  }
  function draw(seq){
    const raw=depth?result?.depthMap:result?.raw||preview;
    $('scale').hidden=!depth;
    if(depth){
      const [near,far]=result.depth_range_mm||[];
      $('scale').replaceChildren();
      add($('scale'),'span',near?near+' mm':'近');
      add($('scale'),'i','');
      add($('scale'),'span',far?far+' mm':'远');
      add($('scale'),'span','黑色 · 无深度');
    }
    canvas.hidden=!raw;
    $('empty').hidden=!!raw;
    canvas.classList.toggle('v-click',!!result&&annotate);
    if(raw){
      render(ctx,raw,selected);
      const id=result?result.seq:seq;
      const state=depth?'配准深度 · 伪彩':result?(continuous?'连续识别':'已冻结'):wrist()?'D435i · 彩色预览':sources[source()];
      $('frame').textContent=[state,raw.width+' × '+raw.height,id!=null?'#'+id:''].filter(Boolean).join(' · ');
    }else{
      ctx.clearRect(0,0,canvas.width,canvas.height);
      $('frame').textContent='';
      $('empty').querySelector('span').textContent=stereo()&&busy===poseProgress?'正在采集并解算六维位姿…':
        source()==='file'?'请选择本地图片':
        source()==='scene'?'请选择同一帧的三个图像文件和标定文件':
        wrist()?'等待腕部彩色帧，请连接 D435i':'等待仿真相机';
    }
    controls();
  }
  // Only the validated stereo response paired with the original virtual wrist capture can be executed.
  function canExecute(){
    const point=result?.detections[selected];
    return active&&simulated()&&simExecute&&result?.source==='sim6'&&simFrame&&model.confirmed&&
      point?.state==='unbound'&&point.decision==='AVAILABLE';
  }
  // The physical console receives a review copy, never an SDK motion target.
  function canSelectField(){
    const p=result?.detections[selected];
    return active&&fieldStereo()&&!blocked()&&!reviewExpired&&model.confirmed&&
      result?.source==='ros6'&&result.tool==='Abc'&&
      result.frame==='Base'&&p?.state==='unbound'&&p.decision==='AVAILABLE'&&
      p.base_tcp_mm.length===3&&p.base_tcp_mm.every(Number.isFinite);
  }
  $('execute').onclick=()=>{
    if(!busy&&online&&canSelectField()){
      const p=result.detections[selected];
      return realSelect({id:result.seq+'-'+p.point_id,label:number(selected)+' · '+result.tool,
        base_tcp_mm:p.base_tcp_mm.slice()});
    }
    if(busy||!online||!canExecute())return;
    const point=result.detections[selected];
    return run(simProgress,async signal=>{
      const error=await simExecute(simFrame,point,signal);
      if(signal.aborted)return;
      if(error)return info(error,true);
      resetResults(false);
      info('已开始单点绑扎仿真');
    });
  };
  function detail(){
    $('detail').hidden=!rebar();
    if(simulated()||fieldStereo()){
      const p=result?.detections[selected];
      $('selection').textContent=p?number(selected)+' · '+states[p.state]:fieldStereo()?'现场单点复核':'仿真单点';
      $('location').textContent=fieldStereo()&&reviewExpired?'状态已变化，请重新识别':!result?'识别后可从图中或列表选择未绑扎点':
        !result.detections.length?'本帧没有检测到交点':
        !result.detections.some(d=>d.state==='unbound')?'本帧识别到的交点均已绑扎':
        !result.detections.some(d=>d.decision==='AVAILABLE')?'本帧无有效位姿，请检查标定与双目画面':
        !p?'请选择位姿有效的未绑扎点':p.state!=='unbound'?'该点已绑扎':
        p.decision!=='AVAILABLE'?'该点未通过位姿筛选':
        '机械臂 Base · mm　'+p.base_tcp_mm.map((v,i)=>'XYZ'[i]+' '+v.toFixed(2)).join('　');
    }
    if(!rebar())return;
    const point=result?.detections[selected];
    $('detailMode').textContent=simulated()?'仅仿真':'只读';
    $('detailTitle').textContent=stereo()?'工具位姿 · Base':'二维交点';
    $('note').textContent=simulated()?'仿真双目深度 · 仅驱动离线模型':
      stereo()?'未验证实机精度，仅供分析。':'彩色图仅输出二维交点，获取位姿请使用双目模式。';
    const slot=$('point');
    slot.replaceChildren();
    if(!point){
      slot.textContent=result?'点击图中标记或列表查看交点详情。':
        stereo()?'仅为通过几何筛选的未绑扎点计算 XYZ 和 RX、RY、RZ。':'使用校正后的交点作为标记中心。';
      return;
    }
    add(slot,'strong',number(selected)+' · '+states[point.state]);
    if(stereo()){
      if(point.decision==='AVAILABLE'){
        const tool=simulated()?'仿真钳口 G':result.tool==='G'?'工具 G':result.tool;
        if(!$('components').hidden)slot.children[0].textContent+=' · '+tool;
        add(slot,'span',($('components').hidden?tool+' · ':'')+'XYZ / mm').className='v-label';
        add(slot,'b',vector(point.base_tcp_mm,3));
        add(slot,'span','RX RY RZ / °').className='v-label';
        add(slot,'b',vector(point.rpy_deg,3));
        add(slot,'span','RX RY RZ / rad').className='v-label';
        add(slot,'b',vector(point.rpy_rad,5));
        if(simulated()&&point.camera_xyz_mm)
          add(slot,'span','相机深度 '+point.camera_xyz_mm[2].toFixed(1)+' mm · '+point.valid_depth_samples+' 个有效采样');
      }else{
        add(slot,'span',point.decision==='TIED'?'已绑扎，无需解算。':
          '位姿已筛除 · '+(point.reasons?.join('、')||'未通过几何检查'));
      }
      return;
    }
    add(slot,'span','(u, v) · px　'+vector(point.center,1));
  }
  function table(){
    const rows=$('rows');
    rows.replaceChildren();
    const list=result?.detections||[];
    const columns=stereo()?['编号','解算结果','Base · X / Y / Z (mm)','RX / RY / RZ (°)']:
      ['编号','模型类别','状态','置信度',rebar()?'交点 (u, v) · px':'框中心 (u, v) · px'];
    container.classList.toggle('v-stereo',!!stereo());
    $('columns').replaceChildren();
    for(const title of columns)add($('columns'),'span',title);
    $('unmapped').hidden=rebar();
    $('valid').hidden=!stereo();
    $('count').textContent=result?list.filter(d=>d.decision==='AVAILABLE').length:'—';
    detail();
    $('total').textContent=result?list.length:'—';
    for(const state of ['unbound','bound','unknown']){
      $(state).textContent=result?list.filter(d=>d.state===state).length:'—';
    }
    const timings=result?.timings_ms;
    const parts=[];
    for(const [key,label] of [['startup','启动'],['detect','检测'],['stereo','双目深度'],['geometry','位姿'],['total','合计']]){
      const ms=timings?.[key];
      if(Number.isFinite(ms)&&ms>=0)parts.push(label+' '+(ms>=1000?(ms/1000).toFixed(2)+' s':Math.round(ms)+' ms'));
    }
    $('timing').hidden=!parts.length;
    $('timing').textContent=parts.join('　·　');
    $('speed').textContent=result?'推理 '+(result.elapsed_ms>1000?
      (result.elapsed_ms/1000).toFixed(1)+' s':result.elapsed_ms.toFixed(1)+' ms'):'推理 — ms';
    if(!list.length){
      add(rows,'div',result?'本帧未检测到符合条件的目标':'识别后点击标记或列表，可定位对应交叉点').className='v-placeholder';
    }
    list.forEach((d,i)=>{
      const row=add(rows,'button','');
      row.className='v-row';
      row.setAttribute('aria-pressed',String(selected===i));
      add(row,'span',number(i));
      if(stereo()){
        const valid=d.decision==='AVAILABLE';
        add(row,'span',decisions[d.decision]).dataset.state=d.decision==='REJECTED'?'unknown':d.state;
        add(row,'span',valid?vector(d.base_tcp_mm):'—');
        add(row,'span',valid?vector(d.rpy_deg):'—');
        row.title=(d.reasons||[]).join('、');
      }else{
        add(row,'span',d.label).title=d.label;
        add(row,'span',states[d.state]).dataset.state=d.state;
        add(row,'span',percent(d.score));
        add(row,'span',vector(d.center,1));
      }
      row.onclick=()=>select(i,false);
    });
  }
  function select(index,reveal){
    if(simulated()&&(busy||continuous))return;
    selected=index===selected?-1:index;
    annotate=true;
    for(const [i,row] of Array.from($('rows').children).entries()){
      row.setAttribute('aria-pressed',String(i===selected));
      if(reveal&&i===selected)row.scrollIntoView({block:'nearest'});
    }
    detail();draw();
    if(simulated()&&simFrame&&result?.source==='sim6'){
      const point=result.detections[selected];
      const eligible=point?.decision==='AVAILABLE'&&point.state==='unbound';
      simSelect?.(eligible?point:null);
      info(eligible?'可在这里或「单点绑扎」中执行所选仿真点':'请手动选择位姿有效的未绑扎点');
    }
  }
  canvas.onclick=event=>{
    if(!annotate||!result)return;
    const rect=canvas.getBoundingClientRect();
    const scale=Math.min(rect.width/canvas.width,rect.height/canvas.height);
    const x=(event.clientX-rect.left-rect.width/2)/scale+canvas.width/2;
    const y=(event.clientY-rect.top-rect.height/2)/scale+canvas.height/2;
    let best=-1,nearest=Infinity;
    result.detections.forEach(({box:[a,b,c,d],center:[u,v]},i)=>{
      const distance=Math.hypot(x-u,y-v)*scale;
      const inside=markerMode==='full'&&x>=a&&x<=c&&y>=b&&y<=d;
      if((inside||distance<=12)&&distance<nearest){best=i;nearest=distance}
    });
    select(best,true);
  };
  $('original').onclick=()=>{depth=annotate=false;draw()};
  $('depth').onclick=()=>{
    if(!result?.depthMap)return;
    depth=annotate=true;
    draw();
  };
  for(const key of markerModes){
    $(key).onclick=()=>{depth=false;markerMode=key;annotate=true;draw()};
  }
  $('clear').onclick=()=>{
    preview=null;
    resetResults();
    info('本次识别结果已清除');
  };

  async function poseImages(data){
    const vec=v=>Array.isArray(v)&&v.length===3&&v.every(Number.isFinite);
    const valid=d=>Number.isInteger(d.point_id)&&d.point_id>=0&&(
      d.decision==='TIED'&&d.state==='bound'||
      d.decision==='REJECTED'&&d.state==='unbound'||
      d.decision==='AVAILABLE'&&d.state==='unbound'&&vec(d.base_tcp_mm)&&vec(d.rpy_deg)&&
      vec(d.rpy_rad)&&vec(d.camera_xyz_mm)&&Array.isArray(d.R_B_G)&&d.R_B_G.length===3&&d.R_B_G.every(vec));
    if(data.frame!=='Base'||(wrist()?data.tool!=='Abc':!['Abc','G'].includes(data.tool))||!data.detections.every(valid)){
      throw Error('六维结果缺少坐标系或有效位姿数据，请检查视觉服务');
    }
    const depthMap=await decode(fromDataURL(data.depth_image));
    const depthFile=fromDataURL(data.depth_png);
    if(depthMap.width!==data.width||depthMap.height!==data.height||depthFile.type!=='image/png'){
      throw Error('深度图与当前帧不匹配，请重新识别');
    }
    return {depthMap,depthFile};
  }
  const poseProgress='正在计算深度和六维位姿，首次运行可能需要数分钟…';
  function detect(repeat){
    if(repeat&&(wrist()||rebar()))return;
    if(wrist()&&blocked())return info(blocked(),true);
    continuous=repeat;
    run(repeat?'连续识别中…':stereo()?poseProgress:'正在识别…',async signal=>{
      stopPreview();
      if(stereo()){
        const pendingImage=scene?.image;
        resetResults(false);
        preview=pendingImage;
        draw();
      }
      try{
        if(changed()){
          const updated=await request('/model',signal,{
            action:'configure',id:model.id,target:'auto',...config(),
            mapping:model.mapping,confirmed:model.confirmed
          });
          if(signal.aborted)return;
          populate(updated);
          stopPreview();
          if(!model||updated.error)throw Error(updated.error||'请重新选择模型');
        }
        const input=simulated()?'sim6':source();
        const path='/detect?source='+input+'&id='+encodeURIComponent(model.id)+
          (rebar()&&revision?'&revision='+encodeURIComponent(revision):'');
        do{
          // Never fall back to the RGB preview on a missing or failed stereo capture.
          const sample=simulated()?await simStereo?.(signal):null;
          if(signal.aborted)return;
          if(input==='sim6'&&(!sample?.frame||typeof sample.body!=='string'||!sample.body.length)){
            throw Error('缺少同一时刻的仿真双目画面和手眼标定，请重新采集');
          }
          const image=input==='sim'?simulation():null;
          const file=sample?sample.body:input==='scene'?scene.body:input==='file'?local.file:image?await png(image):null;
          if(signal.aborted)return;
          const data=await request(path,signal,file,sample||input==='scene'?'application/json':file?.type||'application/octet-stream');
          if(rebar()&&revision&&data.revision&&revision!==data.revision){
            online=false;loaded=false;
            throw Error('识别期间权重已变化，请重新加载并识别');
          }
          if(data.id!==model.id||data.source!==input)throw Error('识别结果不匹配，请重新识别');
          if(rebar()&&data.mode!==(stereo()?'stereo':'rgb'))throw Error('返回的识别模式与图像来源不符');
          const raw=await decode(fromDataURL(data.image));
          if(signal.aborted)return;
          if(raw.width!==data.width||raw.height!==data.height)throw Error('返回的图像尺寸与结果不一致');
          if(sample&&(raw.width!==1280||raw.height!==720))throw Error('仿真双目需要 1280 × 720 彩色图');
          const images=stereo()?await poseImages(data):{};
          if(signal.aborted)return;
          if(image&&(image.width!==raw.width||image.height!==raw.height))throw Error('仿真图像与原始帧尺寸不符');
          simFrame=sample?.frame??null;
          const detections=data.detections.filter(d=>d.state!=='ignore');
          result={...data,image:undefined,depth_image:undefined,depth_png:undefined,...images,raw,detections,model:model.name,
            filename:input==='file'?local.name:undefined};
          loaded=true;
          if(rebar()&&data.prepared!==undefined)prepared=!!data.prepared;
          Object.assign(model,{device:data.device,fallback_reason:data.fallback_reason});
          showDevice();
          selected=stereo()&&!sample?detections.findIndex(d=>d.decision==='AVAILABLE'):-1;
          annotate=true;
          table();draw();
          if(sample)simResults?.(simFrame,detections);
          if(stereo()){
            const rejected=detections.filter(d=>d.decision==='REJECTED').length;
            const next=sample&&detections.some(d=>d.decision==='AVAILABLE')?
              '可到「单点绑扎」选点执行':'深度图可导出 16 位 PNG';
            info('位姿解算完成 · 筛除 '+rejected+' 点 · '+next);
          }else{
            info((repeat?'连续识别中':'识别完成')+' · '+detections.length+(rebar()?' 个交点':' 个目标')+
              (model.confirmed?'':' · 未确认类别映射'));
          }
          if(repeat)await new Promise(resolve=>setTimeout(resolve,180));
        }while(repeat&&!signal.aborted);
      }catch(e){
        if(!signal.aborted)resetResults();
        throw e;
      }
    },!repeat);
  }
  $('once').onclick=()=>detect(false);
  $('continuous').onclick=()=>{
    if(!continuous)return detect(true);
    cancel();
    if(!result)startPreview();
    else{detail();draw()}
    controls();info('已停止连续识别');scheduleStatus();
  };

  function download(file,name){
    const url=URL.createObjectURL(file);
    const a=document.createElement('a');
    a.href=url;a.download='g-robot-'+Date.now()+'-'+name;a.click();
    setTimeout(()=>URL.revokeObjectURL(url),2000);
  }
  $('json').onclick=()=>{
    const {raw,image,depthMap,depthFile,...details}=result;
    download(new Blob([JSON.stringify(details,null,2)],{type:'application/json'}),stereo()?'poses.json':'detections.json');
  };
  $('csv').onclick=()=>{
    if(!stereo()||!result)return;
    const rows=[['ID','frame','tool','base_X_mm','base_Y_mm','base_Z_mm','RX_deg','RY_deg','RZ_deg',
      'RX_rad','RY_rad','RZ_rad','physical_accuracy_verified']];
    for(const d of result.detections){
      if(d.decision==='AVAILABLE'){
        rows.push([d.point_id,result.frame,result.tool,...d.base_tcp_mm,...d.rpy_deg,...d.rpy_rad,false]);
      }
    }
    if(rows.length>1){
      const csv=rows.map(row=>row.join(',')).join('\r\n');
      download(new Blob(['\uFEFF',csv],{type:'text/csv;charset=utf-8'}),'poses.csv');
    }
  };
  $('png').onclick=async()=>{
    if(depth&&result?.depthFile)return download(result.depthFile,'depth-mm-16bit.png');
    const raw=result?.raw||preview;
    if(!raw)return;
    const output=document.createElement('canvas');
    const name=annotate?'annotated.png':'original.png';
    render(output.getContext('2d'),raw);
    try{download(await png(output),name)}catch(e){info(e.message,true)}
  };

  function leave(){
    active=false;
    cancel();stopPreview();closeWeight();
    if($('modal').open)$('modal').close();
    if(handeye.open)handeye.close();
    if(recordDialog.open)recordDialog.close();
    // A sidebar change hands the simulation points to the single-point panel.
    // Keep only their frame token here until the next results reset.
    preview=result=local=scene=null;
    annotate=depth=false;selected=-1;
    canvas.width=canvas.height=1;
    $('rows').replaceChildren();
  }
  function enter(mode,preferBuiltin=false){
    leave();active=true;workspace=mode;site=wristState=null;taughtRevision=undefined;reviewExpired=false;
    populate({active:null,models:[],error:'请从 Studio 后端打开页面以使用模型推理'},served);
    if(served)return refresh(preferBuiltin);
    controls();
  }
  return {enter,leave,enterSimulation:()=>enter('sim',true),enterReal:()=>enter('ros',true)};
};
