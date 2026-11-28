(function () {
  var root = document.documentElement;
  var themeBtn = document.getElementById('theme-toggle');
  function setTheme(t) {
    root.setAttribute('data-theme', t);
    try { localStorage.setItem('rm-theme', t); } catch (e) {}
    themeBtn.setAttribute('aria-label', t === 'dark' ? 'Switch to light theme' : 'Switch to dark theme');
    var m = document.querySelector('meta[name="theme-color"]');
    if (m) m.setAttribute('content', t === 'dark' ? '#0b1220' : '#ffffff');
  }
  setTheme(root.getAttribute('data-theme') || 'light');
  themeBtn.addEventListener('click', function () {
    setTheme(root.getAttribute('data-theme') === 'dark' ? 'light' : 'dark');
  });

  var menuBtn = document.getElementById('menu-toggle');
  var links = document.getElementById('nav-links');
  menuBtn.addEventListener('click', function () {
    var openState = links.classList.toggle('open');
    menuBtn.setAttribute('aria-expanded', String(openState));
    menuBtn.setAttribute('aria-label', openState ? 'Close menu' : 'Open menu');
  });
  links.addEventListener('click', function (e) {
    if (e.target.tagName === 'A') {
      links.classList.remove('open');
      menuBtn.setAttribute('aria-expanded', 'false');
      menuBtn.setAttribute('aria-label', 'Open menu');
    }
  });

  var navA = [].slice.call(links.querySelectorAll('a'));
  function layoutTop(el) {
    var y = 0, n = el;
    while (n) { y += n.offsetTop; n = n.offsetParent; }
    return y;
  }
  function scrollToNavTarget(href, instant) {
    var target = document.querySelector(href);
    if (!target) return;
    target.classList.add('in');
    target.querySelectorAll('.reveal').forEach(function (el) { el.classList.add('in'); });
    var dest = target.querySelector('h2') || target;
    var offset = navOffset() + 14;
    var top = layoutTop(dest) - offset;
    window.scrollTo({ top: Math.max(0, top), behavior: instant ? 'auto' : 'smooth' });
  }
  navA.forEach(function (a) {
    a.addEventListener('click', function (e) {
      var href = a.getAttribute('href');
      if (!href || href.charAt(0) !== '#') return;
      if (!document.querySelector(href)) return;
      e.preventDefault();
      scrollToNavTarget(href, false);
      if (history.pushState) history.pushState(null, '', href);
      else location.hash = href;
    });
  });
  if (location.hash) {
    requestAnimationFrame(function () { scrollToNavTarget(location.hash, true); });
  }
  var secs = navA.map(function (a) { return document.querySelector(a.getAttribute('href')); }).filter(Boolean);
  function navOffset() {
    var nav = document.querySelector('.nav');
    return (nav ? nav.getBoundingClientRect().height : 68) + 2;
  }
  function setActive(id) {
    navA.forEach(function (a) {
      var on = a.getAttribute('href') === '#' + id;
      a.classList.toggle('active', on);
      if (on) a.setAttribute('aria-current', 'page');
      else a.removeAttribute('aria-current');
    });
  }
  function updateActive() {
    if (!secs.length) return;
    var y = window.scrollY + navOffset();
    var current = secs[0].id;
    for (var i = 0; i < secs.length; i++) {
      var top = secs[i].getBoundingClientRect().top + window.scrollY;
      if (top <= y + 1) current = secs[i].id;
    }
    var doc = document.documentElement;
    if (window.innerHeight + window.scrollY >= doc.scrollHeight - 3) {
      current = secs[secs.length - 1].id;
    }
    setActive(current);
  }
  window.addEventListener('scroll', updateActive, { passive: true });
  window.addEventListener('resize', updateActive);
  updateActive();
  if ('IntersectionObserver' in window) {
    var rv = new IntersectionObserver(function (es) {
      es.forEach(function (en) {
        if (en.isIntersecting) { en.target.classList.add('in'); rv.unobserve(en.target); }
      });
    }, { rootMargin: '0px 0px -6% 0px' });
    document.querySelectorAll('.reveal').forEach(function (el) { rv.observe(el); });
  } else {
    document.querySelectorAll('.reveal').forEach(function (el) { el.classList.add('in'); });
  }

  var topBtn = document.getElementById('to-top');
  var navEl = document.querySelector('.nav');
  window.addEventListener('scroll', function () {
    var y = window.scrollY;
    topBtn.classList.toggle('show', y > 500);
    if (navEl) navEl.classList.toggle('scrolled', y > 10);
  }, { passive: true });
  topBtn.addEventListener('click', function () {
    window.scrollTo({ top: 0, behavior: 'smooth' });
  });

  document.querySelectorAll('.code-wrap').forEach(function (w) {
    var b = w.querySelector('.copy'), pre = w.querySelector('pre');
    if (!b || !pre) return;
    b.addEventListener('click', function () {
      var c = pre.querySelector('code');
      var txt = (c || pre).innerText;
      (navigator.clipboard ? navigator.clipboard.writeText(txt) : Promise.reject())
        .then(function () { b.textContent = 'Copied!'; }, function () { b.textContent = 'Press Ctrl+C'; });
      setTimeout(function () { b.textContent = 'Copy'; }, 1600);
    });
  });

  var shots = [].slice.call(document.querySelectorAll('.shot'));
  var chips = [].slice.call(document.querySelectorAll('.chip'));
  var q = document.getElementById('search');
  var empty = document.getElementById('no-results');
  var cat = 'all';
  function filter() {
    var term = (q.value || '').trim().toLowerCase(), n = 0;
    shots.forEach(function (s) {
      var ok = (cat === 'all' || s.dataset.cat === cat) && (!term || s.textContent.toLowerCase().indexOf(term) > -1);
      s.classList.toggle('hide', !ok);
      if (ok) n++;
    });
    empty.style.display = n ? 'none' : 'block';
  }
  chips.forEach(function (c) {
    c.addEventListener('click', function () {
      cat = c.dataset.filter;
      chips.forEach(function (x) { x.setAttribute('aria-pressed', String(x === c)); });
      filter();
    });
  });
  q.addEventListener('input', filter);

  var lb = document.getElementById('lightbox');
  var lbImg = lb.querySelector('img');
  var lbCap = lb.querySelector('p');
  var zoomBtn = lb.querySelector('.zoom');
  var idx = 0, lastFocus = null;

  function visible() { return shots.filter(function (s) { return !s.classList.contains('hide'); }); }
  function setZoom(z) {
    lb.classList.toggle('zoomed', z);
    if (zoomBtn) zoomBtn.setAttribute('aria-pressed', String(z));
  }
  function show(i) {
    var v = visible();
    if (!v.length) return;
    idx = (i + v.length) % v.length;
    var s = v[idx], im = s.querySelector('img');
    setZoom(false);
    lbImg.src = s.dataset.full;
    lbImg.alt = im.alt;
    lbCap.textContent = (idx + 1) + ' / ' + v.length + ' — ' + s.querySelector('figcaption').firstChild.textContent.trim();
  }
  function open(s) {
    lastFocus = document.activeElement;
    show(visible().indexOf(s));
    lb.classList.add('open');
    document.body.style.overflow = 'hidden';
    lb.querySelector('.close').focus();
  }
  function close() {
    setZoom(false);
    lb.classList.remove('open');
    document.body.style.overflow = '';
    if (lastFocus) lastFocus.focus();
  }
  shots.forEach(function (s) { s.querySelector('button').addEventListener('click', function () { open(s); }); });
  lb.querySelector('.close').addEventListener('click', close);
  lb.querySelector('.prev').addEventListener('click', function () { show(idx - 1); });
  lb.querySelector('.next').addEventListener('click', function () { show(idx + 1); });
  if (zoomBtn) zoomBtn.addEventListener('click', function () { setZoom(!lb.classList.contains('zoomed')); });
  lbImg.addEventListener('click', function () { setZoom(!lb.classList.contains('zoomed')); });
  lb.addEventListener('click', function (e) { if (e.target === lb) close(); });

  document.addEventListener('keydown', function (e) {
    if (!lb.classList.contains('open')) return;
    if (e.key === 'Escape') close();
    else if (e.key === 'ArrowRight') show(idx + 1);
    else if (e.key === 'ArrowLeft') show(idx - 1);
    else if (e.key === 'z' || e.key === 'Z') setZoom(!lb.classList.contains('zoomed'));
  });

  var sx = 0, sy = 0;
  lb.addEventListener('touchstart', function (e) {
    var t = e.changedTouches[0]; sx = t.clientX; sy = t.clientY;
  }, { passive: true });
  lb.addEventListener('touchend', function (e) {
    var t = e.changedTouches[0], dx = t.clientX - sx, dy = t.clientY - sy;
    if (Math.abs(dx) > 50 && Math.abs(dx) > Math.abs(dy) * 1.3) show(idx + (dx < 0 ? 1 : -1));
    else if (dy > 90 && Math.abs(dy) > Math.abs(dx) * 1.5) close();
  }, { passive: true });
})();
