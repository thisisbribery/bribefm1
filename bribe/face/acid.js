function acidSvg(p, mouth, brows) {
  var m = mouth, d = (1 - brows) * -14;
  var spray = function (id, f, sc, bl, cut) {
    return '<filter id="' + p + id + '" x="-25%" y="-25%" width="150%" height="160%">' +
      '<feTurbulence type="fractalNoise" baseFrequency="' + f + '" numOctaves="2" seed="11" result="n"/>' +
      '<feDisplacementMap in="SourceGraphic" in2="n" scale="' + sc + '" xChannelSelector="R" yChannelSelector="G" result="d"/>' +
      '<feGaussianBlur in="d" stdDeviation="' + bl + '" result="b"/>' +
      '<feColorMatrix in="n" type="matrix" values="0 0 0 0 0  0 0 0 0 0  0 0 0 0 0  0 0 0 3 ' + cut + '" result="spk"/>' +
      '<feComposite in="b" in2="spk" operator="in" result="over"/>' +
      '<feMerge><feMergeNode in="over"/><feMergeNode in="d"/></feMerge></filter>';
  };
  return '<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" viewBox="-6 -16 172 180" width="688" height="720" aria-hidden="true"><defs>' +
    spray("Spray", 1.3, 3.2, 3.2, -1.25) + spray("SprayText", 1.6, 1.3, 1.4, -1.4) +
    '<path id="' + p + 'Arc" d="M41.2 115.6 A63 63 0 1 1 118.8 115.6"/>' +
    '<mask id="' + p + 'Face"><rect x="-6" y="-16" width="172" height="180" fill="#fff"/>' +
    '<ellipse cx="62" cy="54" rx="6.5" ry="12" fill="#000"/><ellipse cx="98" cy="54" rx="6.5" ry="12" fill="#000"/>' +
    '<path id="' + p + 'Mouth" d="' + acidMouth(m) + '" fill="none" stroke="#000" stroke-width="8.5" stroke-linecap="round"/>' +
    '<path id="' + p + 'Dimp" d="M38 72 q3 7 9 6 M113 78 q6 1 9 -6" fill="none" stroke="#000" stroke-width="' + (5 * Math.max(0, m * 1.6 - 0.6)).toFixed(2) + '" stroke-linecap="round"/>' +
    '<path id="' + p + 'Brows" d="' + acidBrows(d) + '" fill="none" stroke="#000" stroke-width="' + (6.5 * brows).toFixed(2) + '" stroke-linecap="round"/>' +
    '</mask></defs>' +
    '<g filter="url(#' + p + 'SprayText)" fill="#ff1fd6">' +
    '<path d="M35.1 123.5 A73 73 0 1 1 124.9 123.5 M45.5 110.1 A56 56 0 1 1 114.5 110.1" fill="none" stroke="#ff1fd6" stroke-width="2.4" stroke-linecap="round"/>' +
    '<text font-family="Arial Black, Impact, Helvetica, sans-serif" font-weight="900" font-size="11.5" letter-spacing=".5">' +
    '<textPath href="#' + p + 'Arc" xlink:href="#' + p + 'Arc" startOffset="50%" text-anchor="middle">MADE BY BRIBERY ★ MADE BY BRIBERY</textPath></text></g>' +
    '<g filter="url(#' + p + 'Spray)" fill="#ff1fd6">' +
    '<circle cx="80" cy="66" r="52" mask="url(#' + p + 'Face)"/>' +
    '<circle cx="24" cy="38" r="1.6"/><circle cx="139" cy="30" r="1.2"/><circle cx="146" cy="88" r="2"/><circle cx="19" cy="96" r="1.3"/><circle cx="131" cy="122" r="1.1"/>' +
    [[57, 111, 30, 3.6], [74, 117, 13, 2.8], [97, 115, 40, 4.2], [113, 104, 9, 2.6]].map(function (q) {
      var x = q[0], y = q[1], len = q[2], w = q[3];
      return '<path d="M' + (x - w) + ' ' + (y - 6) + ' L' + (x - w * 0.6) + ' ' + (y + len) + ' Q' + x + ' ' + (y + len + w * 1.2) + ' ' + (x + w * 0.6) + ' ' + (y + len) + ' L' + (x + w) + ' ' + (y - 6) + ' Z"/>' +
        '<circle cx="' + x + '" cy="' + (y + len + 0.5) + '" r="' + (w * 1.05).toFixed(2) + '"/>';
    }).join("") + '</g></svg>';
}
function acidMouth(m) {
  return "M" + (50 - 7 * m).toFixed(2) + " " + (86 - 10 * m).toFixed(2) + " Q80 " + (86 + 32 * m).toFixed(2) + " " +
    (110 + 7 * m).toFixed(2) + " " + (86 - 10 * m).toFixed(2);
}
function acidBrows(d) {
  return "M47 " + (29 + d).toFixed(2) + " L73 " + (39.5 + d).toFixed(2) + " M113 " + (29 + d).toFixed(2) + " L87 " + (39.5 + d).toFixed(2);
}
