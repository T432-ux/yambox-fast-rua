import { $, api, icon, screen, state, t } from './shared.js';
import { real } from './real.js';

let cleanup = () => {};
function render() {
  cleanup();
  cleanup = () => {};
  const home = location.hash === '#home';
  const offline = state.data.offline;
  document.documentElement.lang = state.en ? 'en' : 'zh-CN';
  $('#lang').textContent = state.en ? '中文' : 'EN';
  $('#mode').textContent = offline ? t('离线样例', 'Offline') : t('只读观测', 'View only');
  const tabs = [
    ['real', 'camera', t('三路画面', 'Cameras')],
    ['home', 'book', t('使用说明', 'Guide')],
  ];
  $('#mainnav').innerHTML = tabs.map(([key, glyph, title]) =>
    `<a href="#${key}" ${home === (key === 'home') ? 'aria-current="page"' : ''}>${icon(glyph)}${title}</a>`
  ).join('');
  $('#prompt').hidden = !home;
  $('#prompt').textContent = t('返回画面', 'Back');
  $('#prompt').onclick = () => { location.hash = '#real'; };
  if (!home) {
    screen.className = 'real';
    cleanup = real() || cleanup;
    return;
  }
  screen.className = 'page-wrap prose';
  screen.innerHTML = `<h1>YAM Box 02 · Fast-RUA</h1>
    <p>${offline
      ? t('正在查看保存的三路图像与对应深度。没有连接真机。', 'Viewing three saved RGB-D images. No robot connection.')
      : t('只读相机模式。离开预览后相机连接会在空闲约四秒后释放。', 'Camera-only mode. The reader exits after about four idle seconds.')}</p>
    <h3>${t('取点测距', 'Inspect pixels')}</h3>
    <p>${t('点击原图或深度图，查看对应像素沿光轴的距离。黑色表示没有有效深度。提亮只影响显示。', 'Click either view for optical-axis depth. Black means invalid depth. Brightening changes only the display.')}</p>
    <h3>${t('坐标与时间', 'Coordinates and timing')}</h3>
    <p>${t('三台相机没有硬件同步。双腕外参待复核，像素深度不能直接作为运动坐标。', 'The three cameras are not hardware synchronized. Wrist poses are unverified. Depth values are not motion coordinates.')}</p>
    <p><a class="inline-link" href="#real">${t('打开三路画面', 'View cameras')} ${icon('arrow')}</a></p>`;
}
$('#lang').onclick = () => {
  state.en = !state.en;
  localStorage.setItem('board_lang', state.en ? 'en' : 'zh');
  render();
};
api('/work/init').then(data => {
  state.data = data;
  window.addEventListener('hashchange', render);
  render();
}).catch(error => { screen.textContent = error.message; });
