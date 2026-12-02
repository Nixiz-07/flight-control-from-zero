/* Shared presentation for the paper catalogue and detail pages. */
(() => {
  if (!document.getElementById('paper-page-styles')) {
    const style = document.createElement('style');
    style.id = 'paper-page-styles';
    style.textContent = `
      .paper-list { display: grid; grid-template-columns: repeat(auto-fit, minmax(min(100%, 300px), 1fr)); gap: 14px; margin-top: 8px }
      .paper-card { min-height: 205px; justify-content: space-between; padding: 20px; }
      .paper-card .paper-tag { color: var(--warn); font: 600 12px var(--f-mono); letter-spacing: .06em; text-transform: uppercase }
      .paper-card .paper-title { font: 700 21px/1.3 var(--f-head); margin-top: 9px }
      .paper-card .paper-desc { color: var(--soft); font-size: 14.5px; line-height: 1.6; margin-top: 10px }
      .paper-card .paper-link { color: var(--accent); font-size: 13.5px; margin-top: 14px }
      .paper-note { max-width: 76ch; color: var(--soft); font-size: 14px; }
      .paper-body { display: flex; flex-direction: column; gap: 14px; }
      .paper-body > p { max-width: 74ch; }
      .paper-body .paper-section { display: flex; flex-direction: column; gap: 10px; max-width: 78ch; }
      .paper-body h2 { margin-top: 20px; }
      .paper-body h3 { margin-top: 4px; }
      .paper-callout { border-left: 3px solid var(--accent); background: var(--tint); border-radius: 0 10px 10px 0; padding: 14px 18px; max-width: 74ch; }
      .paper-flow { display: grid; grid-template-columns: repeat(auto-fit, minmax(135px, 1fr)); gap: 8px; }
      .paper-flow > div { border: 1px solid var(--line); background: var(--panel); border-radius: 9px; padding: 12px; }
      .paper-flow b { display: block; color: var(--accent); margin-bottom: 4px; }
      .paper-flow span { color: var(--soft); font-size: 13px; line-height: 1.5; }
      .paper-caveat { border: 1px solid color-mix(in oklab, var(--warn) 45%, var(--line)); background: var(--warnbg); border-radius: 10px; padding: 14px 18px; max-width: 74ch; }
      .paper-links { display: flex; flex-wrap: wrap; gap: 8px; }
      .paper-links a { border: 1px solid var(--line); background: var(--panel); padding: 6px 10px; border-radius: 7px; text-decoration: none; font-size: 13.5px; }
      .paper-kicker { font: 600 12px var(--f-mono); letter-spacing: .06em; color: var(--warn); }
      .paper-figure { margin: 0; background: var(--panel); border: 1px solid var(--line); border-radius: 12px; padding: 12px; max-width: 820px; }
      .paper-figure img { display: block; width: 100%; height: auto; border-radius: 7px; }
      .paper-figure figcaption { color: var(--soft); font-size: 13px; line-height: 1.55; padding: 9px 4px 0; }
      .paper-figure a { display: block; border-radius: 7px; overflow: hidden; background: #fff; }
      .paper-figure a:focus-visible { outline: 3px solid var(--accent); outline-offset: 3px; }
      .paper-figure.paper-original img { aspect-ratio: 16 / 10; object-fit: contain; background: #fff; }
      .paper-gallery { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 12px; width: 100%; }
      .paper-gallery .paper-figure { min-width: 0; }
      .paper-gallery .paper-figure figcaption { min-height: 5.2em; }
      .paper-body .paper-section.paper-wide { max-width: 1040px; }
      .paper-equation-group { display: grid; gap: 8px; }
      .paper-equation .eqno { float: right; color: var(--soft); padding-left: 16px; }
      .paper-symbols { display: grid; grid-template-columns: repeat(auto-fit, minmax(180px, 1fr)); gap: 8px; max-width: 900px; }
      .paper-symbols > div { padding: 10px 12px; border: 1px solid var(--line); border-radius: 8px; background: var(--panel); color: var(--soft); font-size: 13.5px; line-height: 1.55; }
      .paper-symbols b { color: var(--text); }
      .paper-reading { margin: 0; padding-left: 1.2em; max-width: 76ch; }
      .paper-reading li { margin: 5px 0; }
      .paper-flow.method { grid-template-columns: repeat(auto-fit, minmax(155px, 1fr)); }
      .paper-diagram { display: grid; grid-template-columns: minmax(0,1fr) auto minmax(0,1fr) auto minmax(0,1fr); align-items: center; gap: 8px; }
      .paper-diagram .node { background: var(--panel); border: 1px solid var(--line); border-radius: 8px; padding: 10px; text-align: center; font-size: 13px; }
      .paper-diagram .node b { display: block; color: var(--accent); }
      .paper-diagram .arr { color: var(--warn); font: 600 20px var(--f-mono); }
      .paper-equation { overflow-x: auto; background: var(--panel); border: 1px solid var(--line); border-radius: 10px; padding: 14px 18px; font: 500 18px/1.7 var(--f-mono); max-width: 74ch; }
      .paper-table-wrap { overflow-x: auto; max-width: 900px; border: 1px solid var(--line); border-radius: 10px; }
      .paper-table { border-collapse: collapse; min-width: 760px; width: 100%; background: var(--panel); font-size: 13.5px; }
      .paper-table th, .paper-table td { border: 1px solid var(--line); padding: 8px 10px; text-align: center; font-variant-numeric: tabular-nums; }
      .paper-table th { background: var(--grid); font-weight: 600; }
      .paper-table tr.ours { background: var(--tint); }
      .paper-table td:first-child, .paper-table th:first-child { text-align: left; }
      @media (max-width: 700px) { .paper-gallery { grid-template-columns: 1fr; } .paper-gallery .paper-figure figcaption { min-height: 0; } }
      @media (max-width: 560px) { .paper-diagram { grid-template-columns: 1fr; } .paper-diagram .arr { transform: rotate(90deg); text-align: center; } .paper-equation { font-size: 15px; padding: 12px; } }
    `;
    document.head.appendChild(style);
  }
})();
