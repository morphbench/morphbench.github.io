/**
 * theme.js: light / dark / follow-the-system, plus the top bar's frosted state.
 *
 *   html[data-theme="light" | "dark"]  explicit choice (saved in localStorage)
 *   no data-theme                      follow prefers-color-scheme
 *
 * Fires `morphbench:theme` on document whenever the effective theme may have
 * changed, so canvas-drawn parts (three.js scene, cytoscape graph) can re-read
 * their colours from the CSS tokens.
 */
(function () {
  var KEY = 'morphbench.theme';
  var root = document.documentElement;
  var media = window.matchMedia ? window.matchMedia('(prefers-color-scheme: dark)') : null;

  function saved() {
    try { return localStorage.getItem(KEY); } catch (e) { return null; }
  }
  function save(v) {
    try {
      if (v === 'auto') localStorage.removeItem(KEY); else localStorage.setItem(KEY, v);
    } catch (e) { /* private mode: the choice lasts for this page only */ }
  }

  function effective() {
    var t = root.getAttribute('data-theme');
    if (t === 'light' || t === 'dark') return t;
    return media && media.matches ? 'dark' : 'light';
  }

  function announce() {
    document.dispatchEvent(new CustomEvent('morphbench:theme', { detail: { theme: effective() } }));
  }

  function syncButtons(choice) {
    var btns = document.querySelectorAll('[data-theme-choice]');
    for (var i = 0; i < btns.length; i++) {
      btns[i].setAttribute('aria-pressed', String(btns[i].getAttribute('data-theme-choice') === choice));
    }
  }

  function apply(choice) {
    if (choice === 'light' || choice === 'dark') root.setAttribute('data-theme', choice);
    else root.removeAttribute('data-theme');
    syncButtons(choice === 'light' || choice === 'dark' ? choice : 'auto');
    save(choice);
    announce();
  }

  window.morphbenchTheme = { effective: effective, set: apply };

  function init() {
    var s = saved();
    syncButtons(s === 'light' || s === 'dark' ? s : 'auto');
    var btns = document.querySelectorAll('[data-theme-choice]');
    for (var i = 0; i < btns.length; i++) {
      btns[i].addEventListener('click', function (e) { apply(e.currentTarget.getAttribute('data-theme-choice')); });
    }
    if (media) {
      var onSystem = function () { if (!root.hasAttribute('data-theme')) announce(); };
      if (media.addEventListener) media.addEventListener('change', onSystem); else media.addListener(onSystem);
    }

    // Top bar: transparent over the hero, frosted once content scrolls under it.
    var bar = document.getElementById('topbar');
    if (bar) {
      var stuck = false;
      var onScroll = function () {
        var s = window.scrollY > 24;
        if (s !== stuck) { stuck = s; bar.classList.toggle('is-stuck', s); }
      };
      window.addEventListener('scroll', onScroll, { passive: true });
      onScroll();
    }
  }

  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init);
  else init();
})();
