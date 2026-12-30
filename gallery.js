// 视频目录与静态播放器。所有媒体都相对当前页面寻址，支持直接打开本地 HTML。
const project = 'https://github.com/Snowed-night/Dog_demo';
const experiments = project + '/blob/main/experiments/collaborative_semgauss/';
const videos = [
  {
    id: 'reel', title: '慧行伴侣', label: '项目集锦', length: 59,
    intro: '看机器狗实地行走，在仿真中完成取物与牵绳引导。',
    description: '一分钟看完实机行走和室内仿真。自主取物、按键开门与牵绳引导在 MuJoCo 中完成，街道和楼梯画面为实拍。',
    chapters: [[0, '实机行走'], [9, '自主建图'], [19.5, '抓取水瓶'], [30.5, '开门取香蕉'], [42.5, '语义感知'], [50.5, '牵绳引导']],
  },
  {
    id: 'online', title: '从空地图自主取水瓶', label: '自主取物', kind: 'MuJoCo 仿真', length: 81,
    intro: '听到「去厨房拿水瓶」，机器狗一边探路一边建图，穿过三道门洞后带瓶返回。',
    description: '合成中文语音触发取物任务。A1 从未知栅格开始探索，遇到手推车时停车让行，再用机身相机定位瓶盖。往返 17.65 米，水瓶最终直立放在绿色标记区。',
    chapters: [[2.6, '建图'], [17.8, '让行'], [24.2, '发现水瓶'], [41.3, '夹取'], [47.9, '返航'], [75, '放置']],
    source: 'online_fetch_demo.py', keywords: 'SLAM 避障 导航 语音控制 自主建图',
  },
  {
    id: 'stairs', title: '楼梯上下行测试', label: '实地行走', kind: '实机实拍', length: 23,
    description: '镜头跟随搭载机械臂的机器狗经过楼梯平台和连续台阶，记录落脚、重心调整和转弯过程。',
    chapters: [[0, '平台出发'], [3.4, '沿台阶下行'], [10.8, '另一侧楼梯']],
  },
  {
    id: 'guide', title: '牵绳引导到沙发旁', label: '辅助引导', kind: 'MuJoCo 仿真', length: 32,
    intro: '左手牵绳，右手持杖。机器狗让过手推车，停下来等待使用者，再一同走向沙发。',
    description: '从对象级地图查找沙发，依据牵引绳两端距离调整随行节奏。使用者采用运动学模型，1,607 个采样点中白杖与机器狗的保守净空最小约 3.6 厘米。',
    chapters: [[0, '听取指令'], [4.7, '避障'], [14.7, '停步等候'], [23.9, '转向沙发']],
    source: 'assistive_guide_demo.py', keywords: '导盲 盲杖 视障人士 避障 白杖',
  },
  {
    id: 'banana', title: '按键开门，取回香蕉', label: '自主取物', kind: 'MuJoCo 仿真', length: 48,
    description: '机械臂按下门边的实体按钮，门扇转开约 88° 后机器狗通过。根据房间和物品名称找到香蕉，用双指夹住，退出门洞后带回。',
    chapters: [[4, '按键'], [11.8, '通过门洞'], [21, '夹取'], [37.5, '送回']],
    views: ['第三视角', '第一视角'], sync: true, source: 'banana_door_demo.py',
  },
  {
    id: 'patrol', title: '公寓巡查与物品识别', label: '语义地图', kind: 'Replica 仿真', length: 40,
    description: '沿 21.14 米仿真路线采集 199 帧图像。Grounding DINO 对 62 个可评估实例中的 41 个通过严格框核验，画面只显示通过多视角核验的预测框。',
    source: 'annotate_patrol.py',
  },
  {
    id: 'street', title: '街道路口与人行道', label: '实地行走', kind: '实机实拍', length: 39,
    description: '从路口的近景到人行道的跟拍，记录携带机械臂的机器狗在铺装路面、路缘和盲道附近的行走状态。',
    chapters: [[0, '路口近景'], [14.3, '沿街行走'], [30.7, '人行道']],
  },
  {
    id: 'bottle', title: '按房间指令取回水瓶', label: '自主取物', kind: 'MuJoCo 仿真', length: 40,
    description: '先通过六个 RGB-D 视角建立物品地图，再根据「去厨房拿水瓶」检索目标。切换到机身视角，可观察蓝色瓶盖和邻近的绿色水杯。',
    chapters: [[0, '查询地图'], [11, '桌前复核'], [17.5, '抬升'], [33.5, '放回']],
    views: ['第三视角', '第一视角'], sync: true, source: 'home_showcase.py',
  },
  {
    id: 'field', title: '牵引随行与绕障', label: '辅助引导', kind: '实机实拍', length: 13,
    description: '在室内障碍场地观察人与机器狗的牵引随行。现场跟拍与手持视角来自两次独立拍摄，切换时从各自片头播放。',
    views: ['现场跟拍', '手持视角'], keywords: '导盲 避障',
  },
  {
    id: 'moved', title: '水瓶移位后的重新定位', label: '自主取物', kind: 'MuJoCo 仿真', length: 40,
    description: '建图后将水瓶挪动约 12.6 厘米。机器狗接近桌面时通过 RGB-D 重新确认物体位置，修正抓取点并带回水瓶。',
    chapters: [[0, '水瓶移位'], [12, '复查位置'], [18, '重新抓取'], [34, '放置']],
    source: 'moved_object_demo.py',
  },
  {
    id: 'hallway', title: '走廊实拍识别标注', label: '语义地图', kind: '实拍分析', length: 9,
    description: '使用外部相机录制的走廊画面进行离线物品检测。画面中的中文框和置信度为模型预测，实拍片段缺少逐帧真值。',
    source: 'annotate_patrol.py',
  },
  {
    id: 'edit', title: '清除地图中的物体语义', label: '语义地图', kind: 'Replica 仿真', length: 13,
    description: '并排查看机身图像、语义融合和编辑结果。清除 4,611 个高斯上的语义向量后，两扇门通过清除核验，一扇窗未达标。几何参数逐项一致。',
    source: 'verify_camera_edit.py',
  },
  {
    id: 'walk', title: '搭载机械臂的室内行走', label: '实地行走', kind: '实机实拍', length: 16,
    description: '机械臂收拢在机器狗背部。近距离观察负载下的步态，再切到走廊跟拍，查看在光滑地面上的移动。',
    chapters: [[0, '负载近景'], [7.4, '走廊跟拍']],
  },
  {
    id: 'sofa', title: '从语义地图检索沙发', label: '语义地图', kind: 'Replica 仿真', length: 29,
    description: '用沙发类别原型查询已有三维语义地图，在可通行网格中选择停靠位置。A1 行走约 3.99 米，片尾从实际到达位姿渲染沙发所在区域。',
    source: 'sim_navigation.py',
  },
  {
    id: 'fetch', title: '固定路线抓取与放置', label: '自主取物', kind: 'MuJoCo 仿真', length: 52,
    description: '在预设桌位和停靠位之间验证抓取流程。相机定位瓶盖，四轴机械臂闭合双指，靠夹持接触和摩擦带回水瓶，落点距标记中心约 3.88 厘米。',
    source: 'dog_fetch_demo.py',
  },
  {
    id: 'scene', title: '三维语义高斯地图漫游', label: '语义地图', kind: '模型演示', length: 12,
    description: '旋转观察三维语义地图，查看不同类别的空间分布和标记位置。浅色背景上可见带语义信息的高斯基元。',
    source: 'semgauss.py',
  },
  {
    id: 'model', title: '机器狗与机械臂结构', label: '结构展示', kind: '模型演示', length: 16,
    description: '从不同角度观察机器狗机身、机械臂安装位置与腿部结构，随后切换到半透明模型视图。',
    chapters: [[0, '外观'], [7.6, '透明结构']],
  },
];

const byId = new Map(videos.map(item => [item.id, item]));
const $ = id => document.getElementById(id);
const featureIds = ['reel', 'online', 'guide'];
const library = videos.slice(1);
const categories = ['全部', '自主取物', '辅助引导', '实地行走', '语义地图', '结构展示'];
const player = $('video');
const viewer = $('viewer');
let feature = 0;
let category = '全部';
let matches = library;
let active;
let view = 0;
let playlist = [];
let returnHash = '';
let copyTimer;

function timeLabel(seconds) {
  return [Math.floor(seconds / 60), Math.floor(seconds % 60)].map(n => String(n).padStart(2, '0')).join(':');
}

function button(text, action) {
  const element = document.createElement('button');
  element.type = 'button';
  element.textContent = text;
  element.addEventListener('click', action);
  return element;
}

function setFeature(index) {
  feature = (index + featureIds.length) % featureIds.length;
  const item = byId.get(featureIds[feature]);
  $('art').src = 'posters/' + item.id + '.jpg';
  $('feature-label').textContent = item.label;
  $('feature-title').textContent = item.title;
  $('feature-title').classList.toggle('long', feature !== 0);
  $('feature-intro').textContent = item.intro;
  $('play-label').textContent = feature === 0 ? '播放集锦' : '播放视频';
  $('hero-time').textContent = timeLabel(item.length);
  Array.from($('feature-tabs').children).forEach((tab, i) => tab.setAttribute('aria-pressed', i === feature));
}

function card(item) {
  const element = button('', () => openPlayer(item, matches));
  element.className = 'card';
  element.setAttribute('aria-label', '播放' + item.title + '，' + item.kind + '，' + timeLabel(item.length));
  element.innerHTML = '<span class="poster"><img alt=""><span class="hover-play"><i class="play"></i></span><time></time></span><span class="title"></span><small></small>';
  element.querySelector('img').src = 'posters/' + item.id + '.jpg';
  element.querySelector('time').textContent = timeLabel(item.length);
  element.querySelector('.title').textContent = item.title;
  element.querySelector('small').textContent = item.kind + '　·　' + item.label;
  if (item.views) {
    const tag = document.createElement('span');
    tag.className = 'views';
    tag.textContent = '双视角';
    element.querySelector('.poster').append(tag);
  }
  return element;
}

function filterLibrary() {
  const query = $('search').value.trim().toLowerCase();
  matches = library.filter(item => {
    const indexed = [item.title, item.kind, item.label, item.description, item.id, item.source, item.keywords].join(' ').toLowerCase();
    return (category === '全部' || category === item.label) && indexed.includes(query);
  });
  $('grid').replaceChildren(...matches.map(card));
  $('empty').hidden = matches.length > 0;
  $('results').textContent = '找到 ' + matches.length + ' 个视频';
  for (const tab of $('filters').children) {
    tab.setAttribute('aria-pressed', tab.textContent === category);
  }
}

function tryPlay() {
  player.play().catch(error => {
    if (error.name === 'NotSupportedError') $('error').hidden = false;
  });
}

function setView(index, fromSwitch = false) {
  if (fromSwitch && index === view) return;
  const resume = fromSwitch && active.sync;
  const currentTime = resume ? player.currentTime : 0;
  const play = !resume || !player.paused;
  const rate = player.playbackRate;
  view = index;
  for (const btn of $('views').children) {
    btn.setAttribute('aria-pressed', btn.dataset.view === String(index));
  }
  $('error').hidden = true;
  const filename = active.id + (index ? '-pov' : '') + '.mp4';
  $('fallback').href = 'media/' + filename;
  player.poster = 'posters/' + active.id + '.jpg';
  player.pause();
  player.replaceChildren();
  if (active.id === 'reel') {
    const track = document.createElement('track');
    track.kind = 'captions';
    track.srclang = 'zh';
    track.label = '中文解说';
    track.src = 'media/reel.vtt';
    player.append(track);
  }
  player.preload = 'metadata';
  player.src = 'media/' + filename;
  player.onloadedmetadata = () => {
    if (currentTime > 0) player.currentTime = Math.min(currentTime, player.duration);
    player.playbackRate = rate;
  };
  if (play) tryPlay();
  history.replaceState(null, '', '#watch/' + active.id + (index ? '/pov' : ''));
}

function openPlayer(item, queue, initialView = 0) {
  if (!viewer.open) {
    returnHash = location.hash.startsWith('#watch/') ? '' : location.hash;
    viewer.showModal();
  }
  active = item;
  playlist = queue;
  viewer.classList.toggle('vertical', item.id === 'field');
  viewer.scrollTop = 0;
  $('now-playing').textContent = item.id === 'reel' ? '慧行伴侣 · 项目集锦' : item.title;
  $('summary').textContent = item.description;
  $('source').href = item.source ? experiments + item.source : project + '#readme';
  $('source').textContent = item.source ? '查看源码 ↗' : '项目说明 ↗';
  $('views').replaceChildren(...(item.views || []).map((name, i) => {
    const btn = button(name, () => setView(i, true));
    btn.dataset.view = i;
    return btn;
  }));
  $('chapters').replaceChildren(...(item.chapters || []).map(([time, label]) => {
    const btn = button(label, () => {
      player.currentTime = time;
      tryPlay();
    });
    const marker = document.createElement('time');
    marker.textContent = timeLabel(time);
    btn.prepend(marker);
    return btn;
  }));
  document.querySelector('.up-next').hidden = queue.length < 2;
  $('copy').textContent = '复制链接';
  setView(item.views ? initialView : 0);
}

function adjacent(step) {
  const index = (playlist.indexOf(active) + step + playlist.length) % playlist.length;
  openPlayer(playlist[index], playlist);
}

function readLink() {
  const [, id, alternate] = location.hash.split('/');
  if (location.hash.startsWith('#watch/') && byId.has(id)) {
    openPlayer(byId.get(id), videos, alternate === 'pov' ? 1 : 0);
  } else if (viewer.open) {
    viewer.close();
  }
}

featureIds.forEach((id, i) => {
  const tab = button('', () => setFeature(i));
  tab.setAttribute('aria-label', byId.get(id).title);
  $('feature-tabs').append(tab);
});
categories.forEach(name => {
  $('filters').append(button(name, () => {
    category = name;
    filterLibrary();
  }));
});
$('feature-play').onclick = () => openPlayer(byId.get(featureIds[feature]), videos);
$('prev').onclick = () => setFeature(feature - 1);
$('next').onclick = () => setFeature(feature + 1);
$('search').oninput = filterLibrary;
$('reset').onclick = () => {
  $('search').value = '';
  category = '全部';
  filterLibrary();
  $('search').focus();
};
$('previous').onclick = () => adjacent(-1);
$('following').onclick = () => adjacent(1);
$('about-button').onclick = () => $('about').showModal();
$('copy').onclick = async () => {
  const url = new URL('https://snowed-night.github.io/Dog_demo/');
  url.hash = location.hash;
  try {
    await navigator.clipboard.writeText(url.href);
    $('copy').textContent = '已复制';
    clearTimeout(copyTimer);
    copyTimer = setTimeout(() => $('copy').textContent = '复制链接', 2000);
  } catch {
    window.prompt('复制此视频链接', url.href);
  }
};
for (const dialog of document.querySelectorAll('dialog')) {
  dialog.querySelector('.close').onclick = () => dialog.close();
  dialog.addEventListener('click', event => {
    if (event.target !== dialog) return;
    const rect = dialog.getBoundingClientRect();
    if (event.clientX < rect.left || event.clientX > rect.right ||
        event.clientY < rect.top || event.clientY > rect.bottom) dialog.close();
  });
}
player.addEventListener('error', () => {
  if (player.hasAttribute('src')) $('error').hidden = false;
});
viewer.addEventListener('close', () => {
  player.pause();
  player.onloadedmetadata = null;
  player.removeAttribute('src');
  player.replaceChildren();
  player.load();
  if (location.hash.startsWith('#watch/')) {
    history.replaceState(null, '', location.pathname + location.search + returnHash);
  }
});
window.addEventListener('hashchange', readLink);
setFeature(0);
filterLibrary();
readLink();
