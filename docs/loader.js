// WebGL が使えれば <app>_gl.js、使えなければ <app>_sw.js（ソフトウェア描画）を読み込む
// ?renderer=gl / ?renderer=sw で手動指定
function hasWebGL() {
  // 判定用の別キャンバスで試す（本番キャンバスで getContext すると 2D/WebGL が固定されてしまう）
  try {
    const c = document.createElement('canvas');
    return !!(window.WebGLRenderingContext && (c.getContext('webgl') || c.getContext('experimental-webgl')));
  } catch (e) { return false; }
}

function startRaylib(app) {
  const q = new URLSearchParams(location.search).get('renderer');
  const gl = hasWebGL();
  const useGL = q === 'gl' ? true : q === 'sw' ? false : gl;
  const label = useGL ? 'WebGL' : 'ソフトウェア';
  const info = document.getElementById('info');
  info.textContent = `${label}版を読み込み中… ${q ? '(手動指定)' : '(自動判定: WebGL ' + (gl ? 'あり' : 'なし') + ')'}`;

  const s = document.createElement('script');
  s.src = `${app}_${useGL ? 'gl' : 'sw'}.js`;
  s.onload = () => {
    createRaylib({
      canvas: document.getElementById('canvas'),
      print: (t) => console.log(t),
      printErr: (t) => console.warn(t),
      setStatus: (t) => { if (t) info.textContent = t; },
    }).then(() => {
      info.textContent = `${label}版で実行中`;
    }).catch((e) => {
      info.textContent = '起動に失敗: ' + e;
    });
  };
  document.body.appendChild(s);
}
