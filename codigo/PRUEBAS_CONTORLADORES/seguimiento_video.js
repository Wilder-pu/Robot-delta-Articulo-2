"use strict";

const cruz = (a,b,c) => (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0]);
let canvasCuadrado;

function cuatroEsquinas(borde) {
  borde.sort((a,b) => a[0]-b[0] || a[1]-b[1]);
  const cadena = puntos => {
    const h = [];
    for (const p of puntos) {
      while (h.length >= 2 && cruz(h.at(-2), h.at(-1), p) <= 0) h.pop();
      h.push(p);
    }
    return h.slice(0,-1);
  };
  const h = cadena(borde).concat(cadena(borde.reverse()));
  while (h.length > 4) {
    let quitar = 0, menor = Infinity;
    for (let j = 0; j < h.length; j++) {
      const area = cruz(h[(j+h.length-1)%h.length], h[j], h[(j+1)%h.length]);
      if (area < menor) { menor = area; quitar = j; }
    }
    h.splice(quitar,1);
  }
  return h;
}

function circulosAmarillos(mascara, gris, ancho, alto) {
  const pendiente = mascara.slice();
  const cola = new Int32Array(mascara.length);
  const circulos = [];
  for (let i=0; i<mascara.length; i++) {
    if (!pendiente[i]) continue;
    let fin = 1, minX = ancho, maxX = 0, minY = alto, maxY = 0, suma = 0;
    pendiente[i] = 0;
    cola[0] = i;
    for (let j=0; j<fin; j++) {
      const p = cola[j], u = p%ancho, v = Math.floor(p/ancho);
      suma += gris[p];
      minX = Math.min(minX,u); maxX = Math.max(maxX,u);
      minY = Math.min(minY,v); maxY = Math.max(maxY,v);
      if (u > 0 && pendiente[p-1]) { pendiente[p-1] = 0; cola[fin++] = p-1; }
      if (u+1 < ancho && pendiente[p+1]) { pendiente[p+1] = 0; cola[fin++] = p+1; }
      if (v > 0 && pendiente[p-ancho]) { pendiente[p-ancho] = 0; cola[fin++] = p-ancho; }
      if (v+1 < alto && pendiente[p+ancho]) { pendiente[p+ancho] = 0; cola[fin++] = p+ancho; }
    }
    if (minX===0 || maxX===ancho-1 || minY===0 || maxY===alto-1) continue;
    const w = maxX-minX+1, h = maxY-minY+1;
    if (Math.min(w,h) < 14 || Math.min(w,h)/Math.max(w,h) < .72 || fin/(w*h) < .30) continue;
    const x = (minX+maxX+1)/2, y = (minY+maxY+1)/2;
    circulos.push({x, y, w, h, fondo:suma/fin});
  }
  return circulos;
}

function detectarCuadrado(video, zona) {
  const izquierda = zona ? Math.max(0, Math.floor(zona.x-zona.radio)) : 0;
  const arriba = zona ? Math.max(0, Math.floor(zona.y-zona.radio)) : 0;
  const derecha = zona ? Math.min(video.videoWidth, Math.ceil(zona.x+zona.radio)) : video.videoWidth;
  const abajo = zona ? Math.min(video.videoHeight, Math.ceil(zona.y+zona.radio)) : video.videoHeight;
  const w = derecha-izquierda, h = abajo-arriba;
  if (w < 20 || h < 20) return null;
  // En 1080p, reducir el cuadro a 960 px puede romper el borde impreso.
  const escala = Math.min(1, (zona ? 420 : 1920)/Math.max(w,h));
  const ancho = Math.round(w*escala), alto = Math.round(h*escala);
  const nativo = ([x,y]) => [izquierda+x*w/ancho, arriba+y*h/alto];
  const canvas = canvasCuadrado ??= document.createElement("canvas");
  if (canvas.width !== ancho) canvas.width = ancho;
  if (canvas.height !== alto) canvas.height = alto;
  const ctx = canvas.getContext("2d", {willReadFrequently:true});
  ctx.drawImage(video, izquierda, arriba, w, h, 0, 0, ancho, alto);
  const rgba = ctx.getImageData(0, 0, ancho, alto).data;
  const mascara = new Uint8Array(ancho*alto);
  const amarillo = new Uint8Array(mascara.length);
  const gris = new Uint8Array(mascara.length);
  for (let i=0; i<mascara.length; i++) {
    const r = rgba[4*i], g = rgba[4*i+1], b = rgba[4*i+2];
    amarillo[i] = Number(r >= 48 && g >= 40 && Math.min(r,g)-b >= 26 && r <= 1.65*g && g <= 1.45*r);
    gris[i] = (77*r + 150*g + 29*b) >> 8;
  }
  const xPrevio = zona ? (zona.x-izquierda)*ancho/w : 0;
  const yPrevio = zona ? (zona.y-arriba)*alto/h : 0;
  const ladoPrevio = zona ? zona.diametro*10*escala : 0;
  const circulos = circulosAmarillos(amarillo, gris, ancho, alto).filter(c =>
    !zona || (Math.min(c.w,c.h) >= 1.55*ladoPrevio && Math.max(c.w,c.h) <= 3.35*ladoPrevio &&
              Math.hypot(c.x-xPrevio,c.y-yPrevio) < Math.max(12,1.5*ladoPrevio)));
  if (!circulos.length) return null;
  for (const c of circulos) {
    // El borde impreso puede verse gris por exposición o compresión.
    const umbral = c.fondo - Math.max(16, .14*c.fondo);
    for (let y=Math.floor(c.y-.36*c.h); y<Math.ceil(c.y+.36*c.h); y++) {
      for (let x=Math.floor(c.x-.36*c.w); x<Math.ceil(c.x+.36*c.w); x++) {
        const i = y*ancho+x;
        if (gris[i] < umbral) mascara[i] = 1;
      }
    }
  }
  const cola = new Int32Array(mascara.length);
  const candidatos = [];
  for (let i=0; i<mascara.length; i++) {
    if (mascara[i] !== 1) continue;
    mascara[i] = 2; cola[0] = i;
    let fin = 1, cortado = false;
    for (let k=0; k<fin; k++) {
      const p = cola[k], x = p%ancho, y = Math.floor(p/ancho);
      if (x===0 || y===0 || x===ancho-1 || y===alto-1) cortado = true;
      for (const q of [x>0 ? p-1 : -1, x<ancho-1 ? p+1 : -1, p-ancho, p+ancho,
                       x>0 ? p-ancho-1 : -1, x>0 ? p+ancho-1 : -1,
                       x<ancho-1 ? p-ancho+1 : -1, x<ancho-1 ? p+ancho+1 : -1]) {
        if (mascara[q] === 1) { mascara[q] = 2; cola[fin++] = q; }
      }
    }
    if (cortado || fin < 30 || fin > .65*mascara.length) continue;
    const borde = [];
    for (let k=0; k<fin; k++) {
      const p = cola[k];
      if (!mascara[p-1] || !mascara[p+1] || !mascara[p-ancho] || !mascara[p+ancho]) {
        borde.push([p%ancho+.5, Math.floor(p/ancho)+.5]);
      }
    }
    const h = cuatroEsquinas(borde);
    if (h.length !== 4) continue;
    const lados = h.map(([x,y], j) => Math.hypot(x-h[(j+1)%4][0], y-h[(j+1)%4][1]));
    const ordenados = [...lados].sort((a,b) => a-b);
    if ((ordenados[1]+ordenados[2])/2 < 9*escala) continue;
    const proporcion = Math.min(...lados)/Math.max(...lados);
    if (proporcion < .47) continue;
    const area = (cruz(h[0],h[1],h[2]) + cruz(h[0],h[2],h[3]))/2;
    const relleno = fin/area;
    const ladoMedio = lados.reduce((s,l) => s+l,0)/4;
    // En un marcador pequeño, los píxeles del borde pueden superar el área
    // del polígono calculada entre los centros de los píxeles de las esquinas.
    if (relleno < .045 || relleno > Math.max(1.18, 1.1+3/ladoMedio)) continue;
    const diametro = ladoMedio/(10*escala);
    if (diametro < .9 || (zona && Math.abs(diametro/zona.diametro-1) > .35)) continue;
    const [a,b,c,d] = h;
    const t = cruz(a,b,d)/(cruz(a,b,d)-cruz(c,b,d));
    const medio = [a[0]+t*(c[0]-a[0]), a[1]+t*(c[1]-a[1])];
    if (!circulos.some(c => Math.hypot(c.x-medio[0],c.y-medio[1]) <= .30*ladoMedio &&
                       Math.min(c.w,c.h) >= 1.55*ladoMedio && Math.max(c.w,c.h) <= 3.35*ladoMedio)) continue;
    // Muestrea el círculo por fuera de cada cara del cuadrado, lejos de las esquinas.
    const caras = h.filter((p,j) => {
      const q = h[(j+1)%4];
      const dx = (p[0]+q[0])/2-medio[0], dy = (p[1]+q[1])/2-medio[1];
      return [1.12,1.24,1.34].filter(k => {
        const x = Math.floor(medio[0]+k*dx), y = Math.floor(medio[1]+k*dy);
        return x>=0 && x<ancho && y>=0 && y<alto && amarillo[y*ancho+x];
      }).length >= 2;
    });
    if (caras.length < 3) continue;
    const centro = nativo(medio);
    if (zona && Math.hypot(centro[0]-zona.x, centro[1]-zona.y) > zona.radio*.55) continue;
    candidatos.push({esquinas:h.map(nativo), diametro, centro});
  }
  if (candidatos.length === 1) return candidatos[0];
  return null;
}

class SeguidorPunto {
  constructor() {
    this.canvas = document.createElement("canvas");
    this.ctx = this.canvas.getContext("2d", {willReadFrequently:true});
  }

  detectar(video, cx, cy, diametro) {
    const radio = diametro*1.7;
    const izquierda = Math.max(0, Math.floor(cx-radio));
    const arriba = Math.max(0, Math.floor(cy-radio));
    const ancho = Math.min(video.videoWidth, Math.ceil(cx+radio))-izquierda;
    const alto = Math.min(video.videoHeight, Math.ceil(cy+radio))-arriba;
    if (ancho < 3 || alto < 3) return null;
    if (this.canvas.width !== ancho) this.canvas.width = ancho;
    if (this.canvas.height !== alto) this.canvas.height = alto;
    this.ctx.drawImage(video, izquierda, arriba, ancho, alto, 0, 0, ancho, alto);
    const rgba = this.ctx.getImageData(0, 0, ancho, alto).data;
    const gris = new Uint8Array(ancho*alto);
    const histograma = new Uint32Array(256);
    for (let i = 0; i < gris.length; i++) {
      gris[i] = (77*rgba[4*i] + 150*rgba[4*i+1] + 29*rgba[4*i+2]) >> 8;
      histograma[gris[i]]++;
    }
    let fondo = 0, acumulado = histograma[0];
    while (acumulado < .78*gris.length && fondo < 255) acumulado += histograma[++fondo];
    if (fondo < 48) return null;
    // El desenfoque dispersa el punto fuera de su diámetro nominal.
    // Umbral relativo al píxel más oscuro cerca del centro esperado.
    let oscuro = fondo;
    for (let i = 0; i < gris.length; i++) {
      const x = izquierda+i%ancho+.5, y = arriba+Math.floor(i/ancho)+.5;
      if (Math.hypot(x-cx,y-cy) <= Math.max(1.4,1.2*diametro)) oscuro = Math.min(oscuro,gris[i]);
    }
    const contraste = fondo-oscuro;
    if (contraste < Math.max(9,.08*fondo)) return null;
    const umbral = fondo - .48*contraste;
    const cola = new Int32Array(gris.length);
    const mascara = Uint8Array.from(gris, p => Number(p < umbral));
    const areaEsperada = Math.PI*(diametro/2)**2;
    let mejor = null, costoMinimo = Infinity;
    for (let i = 0; i < mascara.length; i++) {
      if (!mascara[i]) continue;
      mascara[i] = 0;
      cola[0] = i;
      let fin = 1, sx = 0, sy = 0, peso = 0, intensidad = 0;
      let minX = ancho, maxX = 0, minY = alto, maxY = 0;
      const visitar = j => {
        if (!mascara[j]) return;
        mascara[j] = 0;
        cola[fin++] = j;
      };
      for (let cabeza = 0; cabeza < fin; cabeza++) {
        const j = cola[cabeza];
        const x = j % ancho, y = Math.floor(j/ancho);
        const w = fondo-gris[j];
        intensidad += gris[j];
        peso += w; sx += (x+.5)*w; sy += (y+.5)*w;
        minX = Math.min(minX, x); maxX = Math.max(maxX, x);
        minY = Math.min(minY, y); maxY = Math.max(maxY, y);
        if (x > 0) visitar(j-1);
        if (x < ancho-1) visitar(j+1);
        if (y > 0) visitar(j-ancho);
        if (y < alto-1) visitar(j+ancho);
      }
      if (minX === 0 || maxX === ancho-1 || minY === 0 || maxY === alto-1) continue;
      const w = maxX-minX+1, h = maxY-minY+1;
      const area = fin/areaEsperada;
      const aspecto = w/h;
      if (area < .20 || fin > Math.max(6, 5*areaEsperada) ||
          aspecto < .33 || aspecto > 3 || fin/(w*h) < .40 ||
          fondo-intensidad/fin < .55*contraste) continue;
      const x = izquierda+sx/peso, y = arriba+sy/peso;
      const distancia = Math.hypot(x-cx, y-cy);
      if (distancia > .82*radio) continue;
      const costo = distancia/radio + .35*Math.abs(Math.log(area)) + .25*Math.abs(Math.log(aspecto));
      if (costo < costoMinimo) {
        costoMinimo = costo;
        mejor = [x, y];
      }
    }
    return mejor;
  }
}
