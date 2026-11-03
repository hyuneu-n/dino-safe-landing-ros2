"use strict";
function setDashboardTheme(theme){const dark=theme==='dark';document.documentElement.dataset.theme=dark?'dark':'light';document.querySelector('#theme-toggle').textContent=dark?'라이트 모드':'다크 모드';document.querySelector('#theme-toggle').setAttribute('aria-pressed',String(dark));try{localStorage.setItem('control-room-theme',theme);}catch{}drawMap();}
document.querySelector('#theme-toggle').onclick=()=>setDashboardTheme(document.documentElement.dataset.theme==='dark'?'light':'dark');
let initialTheme='light';try{initialTheme=localStorage.getItem('control-room-theme')||'light';}catch{}setDashboardTheme(initialTheme);
