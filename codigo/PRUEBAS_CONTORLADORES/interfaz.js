"use strict";
const el = id => document.getElementById(id);
const formulario = el("config");
const clave = new URLSearchParams(location.search).get("t");
const nombres = {
  pd: "PD de posición. Las ganancias PI se ponen en cero.",
  pi: "PI de velocidad. Las ganancias PD se ponen en cero.",
  pd_pi: "PD de posición y PI de velocidad. Los valores iniciales corresponden a H7.",
  mpc: "MPC articular con horizonte y pesos ajustables.",
  cinematica: "La cinemática inversa envía posiciones articulares en lazo abierto durante el recorrido. Encoders e IMU registran la respuesta."
};
let previo, grafico = {}, seleccionado, historial = [], estado, ocupado = false, peticion = false;
let camposPorModo;
let vivo;
const ajustesPorModo = {};
const flechasManual = [...el("mandoManual").querySelectorAll("[data-eje]")];
let ultimoId = null, relojOffset, mejorRTT = Infinity, relojDesde = 0;
let archivoURL, pixel, marcas = [], muestras = [], cambios = [];
let cuadradosVideo = [], inicioVideo, puntosVideo = [], descartadosVideo = 0;
let capturaVideo, guardandoVideo = false;
let abriendoCamara = false, sesionCamara, urlRescate;
let aCoordenadasXY;
const camara = typeof CamaraEnVivo === "function" ? new CamaraEnVivo(el("videoEnVivo"), el("trayCamara"),
  (texto, error) => mensaje("estadoCamara", texto, error),
  (sesion, blob) => {
    sesion.blob = blob;
    guardarGrabacionCamara(sesion);
  }) : null;
const num = (x, n = 3) => x == null ? "—" : Number(x).toLocaleString("es-CO", {minimumFractionDigits:n, maximumFractionDigits:n});
function url(ruta, datos = {}) {
  return ruta + "?" + new URLSearchParams({t:clave, ...datos});
}
async function api(ruta, datos, query) {
  const r = await fetch(url(ruta, query), datos === undefined ? {} : {
    method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify(datos)
  });
  let j;
  try { j = await r.json(); } catch { throw new Error("El servidor devolvió una respuesta inválida."); }
  if (!r.ok) throw new Error(j.error || "Error de comunicación.");
  return j;
}
function mensaje(id, texto, error = false) {
  const d = el(id);
  if (d.textContent !== texto) d.textContent = texto;
  d.classList.toggle("error", error);
}
function datos() {
  const parametros = Object.fromEntries([...el("camposAjustes").querySelectorAll("input")].map(
    campo => [campo.dataset.parametro, campo.valueAsNumber]));
  return {...Object.fromEntries(new FormData(formulario)), parametros,
    confirmado:el("confirmado").checked, clave:previo?.clave};
}
function mostrarAjustes() {
  const modo = el("controlador").value;
  el("controlInfo").textContent = nombres[modo];
  const campos = Object.entries(camposPorModo?.[modo] || {});
  el("ajustes").hidden = !campos.length;
  const valores = ajustesPorModo[modo] ??= {};
  const etiquetas = campos.map(([k, info]) => {
    const etiqueta = document.createElement("label");
    etiqueta.className = "campo";
    etiqueta.textContent = info.etiqueta;
    const campo = document.createElement("input");
    campo.type = "number";
    campo.min = info.min;
    campo.max = info.max;
    campo.step = info.entero ? "1" : "any";
    campo.required = true;
    campo.dataset.parametro = k;
    campo.value = valores[k] ?? info.defecto;
    campo.addEventListener("input", () => { valores[k] = campo.value; });
    etiqueta.append(campo);
    return etiqueta;
  });
  el("camposAjustes").replaceChildren(...etiquetas);
}
function actualizarEtiquetaTamano() {
  el("tamanoEtiqueta").textContent = {
    cuadrado:"Lado (mm)", circulo:"Diámetro (mm)", hexagono:"Distancia entre caras (mm)"
  }[el("figura").value];
}
function controles() {
  const bloqueado = ocupado || peticion;
  const videoActivo = Boolean(capturaVideo) || guardandoVideo;
  for (const e of formulario.elements) {
    if (e.id !== "paro") e.disabled = bloqueado;
  }
  el("inicio").disabled = bloqueado || videoActivo || abriendoCamara || Boolean(sesionCamara) ||
    (camara?.flujo && !camara.lista) || !camposPorModo || !previo || !el("nombrePasada").value.trim() ||
    !el("confirmado").checked || !estado?.imu.ok || estado.manual;
  el("home").disabled = bloqueado || videoActivo || !estado || estado.manual;
  el("paro").disabled = !ocupado;
  const manual = Boolean(estado?.manual);
  el("activarManual").disabled = bloqueado || videoActivo || !estado?.imu.ok || manual;
  el("terminarManual").disabled = bloqueado || !manual;
  el("paroManual").disabled = !ocupado || (!manual && estado?.actual.operacion !== "manual");
  el("usarInicioManual").disabled = bloqueado || !estado?.posicion_manual;
  const velocidadManual = formulario.elements.namedItem("velocidad");
  const velocidadValida = velocidadManual.validity.valid && Number.isFinite(velocidadManual.valueAsNumber);
  el("velocidadManual").textContent = velocidadValida
    ? "Velocidad pico solicitada · " + velocidadManual.value + " mm/s"
    : "Indica una velocidad entre 5 y 300 mm/s.";
  for (const boton of flechasManual) boton.disabled = bloqueado || !manual || !velocidadValida;
  if (camara) {
    el("abrirCamara").disabled = bloqueado || abriendoCamara || Boolean(camara.flujo);
    el("fuenteCamara").disabled = el("abrirCamara").disabled;
    el("cerrarCamara").disabled = !camara.flujo || Boolean(sesionCamara);
  }
  revisarVideo();
}

el("abrirCamara")?.addEventListener("click", async () => {
  abriendoCamara = true;
  controles();
  try {
    await camara.abrir(el("fuenteCamara").value === "celular" ? url("/camara-celular") : null);
    el("vistaCamara").hidden = false;
  } catch (e) {
    mensaje("estadoCamara", e.message, true);
  } finally {
    abriendoCamara = false;
    controles();
  }
});
el("cerrarCamara")?.addEventListener("click", () => {
  camara.cerrar();
  el("vistaCamara").hidden = true;
  mensaje("estadoCamara", "Cámara cerrada.");
  controles();
});
window.addEventListener("beforeunload", e => {
  if (!sesionCamara) return;
  e.preventDefault();
  e.returnValue = "";
});

async function guardarGrabacionCamara(sesion) {
  if (!sesion.finalizada || !sesion.blob || sesion.guardando) return;
  sesion.guardando = true;
  const enlace = el("rescateCamara");
  try {
    if (!sesion.blob.size) throw new Error("La cámara no entregó video en esta pasada.");
    if (!sesion.id) throw new Error("La grabación no quedó vinculada a una pasada.");
    mensaje("estadoGrabacion", "Guardando la grabación en la pasada…");
    const respuesta = await fetch(url("/grabacion", {id:sesion.id}), {method:"POST", body:sesion.blob});
    const info = await respuesta.json();
    if (!respuesta.ok) throw new Error(info.error || "No se pudo guardar el video.");
    mensaje("estadoGrabacion", "Procesando automáticamente el recorrido de la cámara…");
    try {
      const procesada = await api("/video-xy", {id:sesion.id,
        inicio_grabacion_unix_s:sesion.inicioUnix, resolucion_px:sesion.resolucion, fotogramas:sesion.fotogramas});
      mensaje("estadoGrabacion", (sesion.error ? sesion.error + " " : "") +
        "Video y trayectoria guardados · " + procesada.muestras + " muestras en milímetros.");
    } catch (e) {
      mensaje("estadoGrabacion", "Video guardado. No se pudo calcular la trayectoria. " + e.message, true);
    }
    if (!ocupado && (!seleccionado || seleccionado.id === sesion.id) && historial.some(r => r.id === sesion.id)) {
      await mostrar(sesion.id).catch(() => {});
    }
  } catch (e) {
    if (sesion.blob.size) {
      if (urlRescate) URL.revokeObjectURL(urlRescate);
      urlRescate = URL.createObjectURL(sesion.blob);
      enlace.href = urlRescate;
      enlace.download = (sesion.id || "camara_delta") + ".webm";
      enlace.hidden = false;
    }
    mensaje("estadoGrabacion", e.message, true);
  } finally {
    if (sesionCamara === sesion) sesionCamara = null;
    controles();
  }
}
formulario.addEventListener("input", e => {
  if (e.target.dataset.parametro) return;
  if (e.target.id === "figura") actualizarEtiquetaTamano();
  if (e.target.id === "anclaje") {
    const inicio = e.target.value === "inicio";
    el("etiquetaX").textContent = inicio ? "Inicio X (mm)" : "Centro X (mm)";
    el("etiquetaY").textContent = inicio ? "Inicio Y (mm)" : "Centro Y (mm)";
  }
  if (e.target.id === "anclaje" || ["x", "y", "z"].includes(e.target.name)) {
    el("confirmado").checked = false;
  }
  if (!["confirmado", "controlador", "nombrePasada"].includes(e.target.id)) {
    previo = null;
    if (!seleccionado) { grafico = {}; dibujar(); }
    el("meta").textContent = "";
    renderHistorial();
  }
  controles();
});
el("tray").addEventListener("click", e => {
  if (ocupado || peticion || el("anclaje").value !== "inicio" ||
      !previo || seleccionado || !aCoordenadasXY) return;
  const caja = el("tray").getBoundingClientRect();
  const [x, y] = aCoordenadasXY(e.clientX-caja.left, e.clientY-caja.top);
  formulario.elements.namedItem("x").value = x.toFixed(2);
  const campoY = formulario.elements.namedItem("y");
  campoY.value = y.toFixed(2);
  campoY.dispatchEvent(new Event("input", {bubbles:true}));
  el("prev").click();
});
el("controlador").addEventListener("change", () => {
  mostrarAjustes();
  controles();
});
el("restaurarAjustes").onclick = () => {
  delete ajustesPorModo[el("controlador").value];
  mostrarAjustes();
  controles();
};
el("prev").onclick = async () => {
  if (!formulario.reportValidity()) return;
  const entrada = datos();
  peticion = true;
  controles();
  try {
    previo = await api("/previsualizar", entrada);
    seleccionado = null;
    grafico = {ref:previo.puntos};
    el("meta").textContent = num(previo.duracion_s, 2) + " s";
    el("detalle").replaceChildren();
    mensaje("estado", "Trayectoria lista. El robot valida el espacio antes del homing.");
    renderHistorial();
    dibujar();
    revisarOptica();
  } catch (e) {
    mensaje("estado", e.message, true);
  } finally {
    peticion = false;
    controles();
  }
};
formulario.onsubmit = async e => {
  e.preventDefault();
  if (el("inicio").disabled) return;
  const entrada = datos();
  peticion = true;
  controles();
  let grabando;
  try {
    if (camara?.flujo) {
      grabando = camara.iniciar(Number.isFinite(relojOffset) ? relojOffset : 0);
      sesionCamara = grabando;
      mensaje("estadoGrabacion", "Grabando la pasada…");
    }
    const inicio = await api("/iniciar", entrada);
    if (grabando) grabando.id = inicio.id;
    ocupado = true;
    el("nombrePasada").value = "";
    el("confirmado").checked = false;
    mensaje("estado", "Pasada solicitada.");
  } catch (error) {
    if (grabando) {
      grabando.finalizada = true;
      camara.detener();
      guardarGrabacionCamara(grabando);
    }
    mensaje("estado", error.message, true);
  } finally {
    peticion = false;
    controles();
  }
};
el("paro").onclick = async () => {
  try { await api("/parar", {}); mensaje("estado", "Paro solicitado."); }
  catch (e) { mensaje("estado", e.message, true); }
};
async function solicitarManual(accion, datos = {}) {
  peticion = true;
  controles();
  try {
    await api("/manual/" + accion, datos);
    ocupado = true;
    await refrescar();
  } catch (e) {
    mensaje("estadoManual", e.message, true);
  } finally {
    peticion = false;
    controles();
  }
}
el("activarManual").onclick = () => {
  if (window.confirm("El robot hará Home antes de activar las flechas. ¿Está despejado el recorrido?")) {
    solicitarManual("activar", {confirmado:true});
  }
};
el("terminarManual").onclick = () => solicitarManual("terminar");
el("paroManual").onclick = el("paro").onclick;
for (const boton of flechasManual) {
  boton.onclick = () => solicitarManual("mover", {eje:boton.dataset.eje,
    sentido:Number(boton.dataset.sentido), paso:Number(el("pasoManual").value),
    velocidad:formulario.elements.namedItem("velocidad").valueAsNumber});
}
el("usarInicioManual").onclick = () => {
  const anclaje = el("anclaje");
  anclaje.value = "inicio";
  for (const [i, eje] of [..."xyz"].entries()) {
    formulario.elements.namedItem(eje).value = estado.posicion_manual[i].toFixed(2);
  }
  anclaje.dispatchEvent(new Event("input", {bubbles:true}));
  el("prev").click();
};
el("home").onclick = async () => {
  if (!window.confirm(estado.simulacion ? "¿Ejecutar Home simulado?" :
    "Home mueve los brazos hasta los finales de carrera. ¿Está despejado el recorrido?")) return;
  peticion = true;
  controles();
  try {
    await api("/home", {confirmado:true});
    ocupado = true;
    el("confirmado").checked = false;
    mensaje("estado", "Home solicitado.");
  } catch (e) {
    mensaje("estado", e.message, true);
  } finally {
    peticion = false;
    controles();
  }
};

async function mostrarEnVivo(id) {
  const lote = await api("/telemetria", undefined, vivo?.id === id ? vivo : {});
  if (lote.id !== id) return;
  if (vivo?.id !== id) {
    seleccionado = null;
    reiniciarOptica();
    revisarOptica();
    el("detalle").replaceChildren();
    grafico = {ref:lote.referencia, fk:[], imu:[], exceso_perpendicular:[], enVivo:true};
  }
  vivo = {id, pos:lote.siguiente_pos, imu:lote.siguiente_imu};
  grafico.fk.push(...lote.posicion.map(fila => fila.slice(1)));
  if (lote.imu.length) {
    const desde = lote.imu.at(-1)[0] - 8;
    grafico.imu = grafico.imu.concat(lote.imu).filter(fila => fila[0] >= desde);
    grafico.exceso_perpendicular = grafico.exceso_perpendicular
      .concat(lote.exceso_perpendicular || []).filter(fila => fila[0] >= desde);
  }
  if (lote.referencia || lote.posicion.length || lote.imu.length) dibujar();
}

async function refrescar() {
  try {
    if (!camposPorModo) {
      camposPorModo = await api("/parametros");
      mostrarAjustes();
    }
    const antes = Date.now();
    const faseAnterior = estado?.actual.fase;
    estado = await api("/estado");
    const ahora = Date.now();
    const idaVuelta = ahora-antes;
    if (idaVuelta < mejorRTT || ahora-relojDesde > 30000) {
      relojOffset = estado.reloj_unix_s*1000 - (antes+ahora)/2;
      mejorRTT = idaVuelta;
      relojDesde = ahora;
    }
    const {imu, actual, simulacion} = estado;
    ocupado = estado.ocupado;
    const posManual = estado.posicion_manual;
    el("posicionManual").textContent = posManual ? "XYZ estimada · " +
      posManual.map((v, i) => "XYZ"[i] + " " + num(v, 2)).join(" · ") + " mm" : "";
    if (actual.operacion === "manual") mensaje("estadoManual", actual.mensaje, actual.fase === "incompleto");
    if (sesionCamara?.id && actual.id === sesionCamara.id) {
      if (actual.inicio_referencia_unix_s) {
        sesionCamara.trazarDesde = sesionCamara.inicio +
          (actual.inicio_referencia_unix_s-sesionCamara.inicioUnix)*1000;
      }
      if (!ocupado) {
        sesionCamara.finalizada = true;
        camara.detener();
        guardarGrabacionCamara(sesionCamara);
      }
    }
    if (ocupado && capturaVideo) finalizarVideo("Seguimiento pausado mientras el robot está en movimiento.");
    el("entorno").textContent = simulacion ? "Simulación" : "Robot físico";
    if (simulacion) el("textoConfirmacion").textContent = "Confirmo el inicio de la pasada simulada.";
    el("imu").textContent = imu.ok ? (simulacion ? "IMU simulada" : "BNO055 activo") +
      " · a = [" + imu.a.map(v => num(v, 2)).join(", ") + "] m/s² · " + imu.n + " muestras" :
      "IMU sin lectura · " + (imu.error || "esperando muestras");
    el("imu").classList.toggle("error", !imu.ok);
    el("idPasada").textContent = actual.nombre || actual.id || "";
    if (ocupado || (actual.id && actual.id !== ultimoId) ||
        (actual.operacion === "home" && actual.fase !== faseAnterior)) {
      const progreso = actual.t_s === undefined ? "" : " " + num(Math.max(0, actual.t_s), 1) + " / " + num(actual.duracion_s, 1) + " s";
      mensaje("estado", actual.mensaje + progreso, actual.fase === "incompleto");
    }
    if (ocupado && actual.id) {
      await mostrarEnVivo(actual.id);
    } else if (!ocupado && actual.id !== ultimoId) {
      await recargarHistorial();
      if (actual.id && historial.some(r => r.id === actual.id)) await mostrar(actual.id);
      ultimoId = actual.id;
      vivo = null;
    }
  } catch (e) {
    mensaje("estado", e.message, true);
  } finally {
    controles();
    setTimeout(refrescar, 220);
  }
}
setInterval(() => {
  if (relojOffset !== undefined) el("reloj").textContent = new Date(Date.now()+relojOffset).toISOString().slice(11, 23) + " UTC";
}, 33);

async function recargarHistorial() {
  historial = await api("/historial");
  renderHistorial();
}
function renderHistorial() {
  const grupo = previo ? previo.clave : seleccionado?.comparacion;
  el("agrupacion").textContent = grupo ? "Las filas resaltadas comparten la misma trayectoria temporizada." :
    "Previsualiza una trayectoria para identificar las pasadas comparables.";
  const filas = historial.map(r => {
    const tr = document.createElement("tr");
    tr.dataset.mismo = r.comparacion === grupo && r.estado === "completo";
    const celda = tr.insertCell();
    celda.className = "nombre-pasada";
    const fecha = r.id.split("_").slice(0, 2).join(" ");
    if (r.nombre) {
      const nombre = document.createElement("strong");
      nombre.textContent = r.nombre;
      const fechaPasada = document.createElement("small");
      fechaPasada.textContent = fecha;
      celda.append(nombre, document.createElement("br"), fechaPasada);
    } else {
      celda.textContent = fecha;
    }
    const campos = [r.etiqueta,
      r.trayectoria.figura + " · " + num(r.trayectoria.velocidad_mm_s, 0) + " mm/s",
      num(r.seguimiento_fk?.rms_mm), num(r.seguimiento_fk?.pico_mm),
      num(r.vibracion?.rms_4_35_m_s2), r.estado];
    for (const valor of campos) {
      const td = tr.insertCell();
      td.textContent = valor;
    }
    const b = document.createElement("button");
    b.textContent = "Ver";
    b.onclick = () => mostrar(r.id).catch(e => mensaje("estado", e.message, true));
    tr.insertCell().append(b);
    return tr;
  });
  el("historial").replaceChildren(...filas);
}
async function mostrar(id) {
  if (ocupado) return;
  const r = historial.find(f => f.id === id);
  const detalle = await api("/detalle", undefined, {id});
  if (ocupado) return;
  if (seleccionado?.id !== id) reiniciarOptica();
  seleccionado = r;
  grafico = detalle;
  el("meta").textContent = r.trayectoria.figura + " · " + num(r.trayectoria.duracion_s, 2) + " s";
  const resumen = document.createElement("div");
  const inicio = r.inicio_referencia_utc || "sin inicio registrado";
  if (r.nombre) {
    const nombre = document.createElement("h3");
    nombre.textContent = r.nombre;
    resumen.append(nombre);
  }
  resumen.append(r.etiqueta + " · t = 0 UTC " + inicio + " · " + r.comparacion);
  const parametros = Object.entries(r.ganancias || r.parametros || r.mpc || {})
    .filter(([, valor]) => typeof valor === "number");
  if (parametros.length) {
    const valores = document.createElement("p");
    valores.textContent = parametros.map(([k, v]) => {
      const etiqueta = camposPorModo?.[r.controlador]?.[k]?.etiqueta || k;
      return etiqueta + " = " + v.toLocaleString("es-CO", {maximumFractionDigits: 8});
    }).join(" · ");
    resumen.append(valores);
  }
  if (r.error) {
    const error = document.createElement("p");
    error.textContent = r.error;
    resumen.append(error);
  }
  if (detalle.optica) {
    const opt = document.createElement("p");
    opt.textContent = "Video XY · RMS " + num(detalle.optica.rms_mm) + " mm · pico " +
      num(detalle.optica.pico_mm) + " mm · " + detalle.optica.muestras + " fotogramas";
    resumen.append(opt);
    if (detalle.optica.diferencia_fk) {
      const dif = document.createElement("p");
      dif.textContent = "Diferencia entre video y FK en XY · RMS " +
        num(detalle.optica.diferencia_fk.rms_mm) + " mm.";
      resumen.append(dif);
    }
  }
  const enlaces = document.createElement("div");
  enlaces.className = "fila";
  const archivos = ["informe.md", "resumen.json", "seguimiento.csv", "imu.csv"];
  if (detalle.ref.length) archivos.push("referencia.csv");
  if (detalle.optica) archivos.push("optica.csv", "optica.json");
  if (detalle.grabacion) archivos.push("video_camara.webm");
  for (const archivo of archivos) {
    const a = document.createElement("a");
    a.href = url("/descarga", {id, archivo});
    a.download = id + "_" + archivo;
    a.textContent = archivo;
    enlaces.append(a);
  }
  el("detalle").replaceChildren(resumen, enlaces);
  mostrarPosicionIMU(detalle.inercial, id);
  el("resultadoVideo").hidden = !detalle.video;
  el("comparacionCentrada").hidden = !detalle.video_centrado;
  const esquinas = detalle.video_esquinas || [];
  for (const clave of ["claveEsquinasVideo", "claveEsquinasCentradas"]) {
    if (el(clave)) el(clave).hidden = !esquinas.length;
  }
  if (el("fotogramasEsquinas")) {
    el("fotogramasEsquinas").textContent = esquinas.length ?
      "Cuatro esquinas · tiempos del video: " + esquinas.map(e => num(e.t_video_s, 3) + " s").join(" · ") :
      r.trayectoria.figura === "cuadrado" ? "Faltan fotogramas válidos cerca de una o más esquinas." : "";
  }
  if (detalle.video_centrado) {
    const {traslado_mm:[x,y], error} = detalle.video_centrado;
    const [t0,t1] = detalle.video.comparacion.cobertura_s;
    const duracion = r.trayectoria.duracion_s;
    el("errorContorno").textContent = error ? "Error de seguimiento XY · RMS " + num(error.rms_mm, 2) +
      " mm · máximo " + num(error.pico_mm, 2) + " mm · P95 " + num(error.p95_mm, 2) +
      " mm · " + error.muestras + " fotogramas" : "Falta un contorno de referencia para calcular el error.";
    el("resumenCentrado").textContent = "Traslado del video para hacer coincidir los centros · X " +
      num(x, 2) + " mm · Y " + num(y, 2) + " mm. Tramo medido " + num(t0, 2) + "–" +
      num(t1, 2) + " s de " + num(duracion, 2) + " s de referencia.";
    el("leyendaEncCentrada").hidden = !detalle.video_centrado.encoders?.length;
  }
  if (detalle.video) {
    el("optica").open = true;
    const v = detalle.video;
    const comparacion = v.comparacion;
    el("leyendaRefVideo").hidden = !comparacion;
    el("leyendaEncVideo").hidden = !detalle.video_fk?.length;
    const tramos = [v.muestras + " fotogramas", num(v.cobertura_s[0], 2) + "–" + num(v.cobertura_s[1], 2) + " s del video"];
    if (v.recorrido_mm != null) tramos.push("Recorrido " + num(v.recorrido_mm, 2) + " mm");
    const cal = v.calibracion;
    if (cal?.metodo === "plano_c270_32cm") {
      tramos.push("Calibración del plano · C270 a 32 cm");
      if (v.origen_deteccion) tramos.push(v.origen_deteccion);
    } else if (cal?.metodo === "cuadrado_por_fotograma" && cal.escala_equivalente_mm_por_pixel) {
      const [min, max] = cal.escala_equivalente_mm_por_pixel;
      tramos.push("Escala local " + num(min, 3) + "–" + num(max, 3) + " mm/px");
      if (cal.mediana_mm_por_pixel != null) tramos.push("mediana " + num(cal.mediana_mm_por_pixel, 3) + " mm/px");
    } else if (cal?.mm_por_pixel != null) {
      tramos.push("Escala fija " + num(cal.mm_por_pixel, 3) + " mm/px");
    }
    if (v.fotogramas_descartados) tramos.push(v.fotogramas_descartados + " fotogramas descartados");
    if (v.centros_geometricos) tramos.push(v.centros_geometricos + " fotogramas con centro geométrico");
    if (v.centros_circulo) tramos.push(v.centros_circulo + " fotogramas con centro del círculo amarillo");
    if (comparacion) {
      tramos.push("Error XY RMS " + num(comparacion.rms_mm, 2) + " mm",
        "pico " + num(comparacion.pico_mm, 2) + " mm");
    }
    el("resumenVideo").textContent = tramos.join(" · ");
    const archivos = cal?.metodo === "plano_c270_32cm"
      ? ["video_plano.csv", "video_xy.csv", "video_xy.json"] : ["video_xy.csv", "video_xy.json"];
    el("archivosVideo").replaceChildren(...archivos.map(archivo => {
      const a = document.createElement("a");
      a.href = url("/descarga", {id, archivo});
      a.download = id + "_" + archivo;
      a.textContent = archivo;
      return a;
    }));
    el("filasVideo").replaceChildren(...detalle.video_xy.map(fila => {
      const tr = document.createElement("tr");
      for (const valor of fila) tr.insertCell().textContent = num(valor);
      return tr;
    }));
  }
  dibujar();
  renderHistorial();
  revisarOptica();
}

function dibujar() {
  el("ventanaVibracion").textContent = grafico.enVivo ? "Últimos 8 s" : "";
  dibujarAceleracion("vibracion", grafico.imu || [], ["#83edcc", "#ffc58e", "#b5afff"]);
  dibujarAceleracion("excesoPerpendicular", grafico.exceso_perpendicular || [], ["#70ccff"], true);
  const estimada = grafico.fk?.at(-1);
  el("posicionEstimada").textContent = estimada ? "Posición estimada · " +
    estimada.map((v, i) => "XYZ"[i] + " " + num(v, 2)).join(" · ") + " mm" : "";
  const inicio = grafico.ref?.[0];
  const tray = el("tray");
  const seleccionable = previo && !seleccionado && el("anclaje").value === "inicio";
  aCoordenadasXY = dibujarXY(tray, [[grafico.ref, "#83edcc"], [grafico.fk, "#ffc58e"], [grafico.opt, "#b5afff"],
                                  [inicio ? [inicio] : [], "#ffffff"]],
                            grafico.enVivo ? estimada : null, "Previsualiza la trayectoria o abre una pasada.");
  tray.style.cursor = seleccionable ? "crosshair" : "";
  el("puntoInicio").textContent = inicio ? "Inicio XYZ: " +
    inicio.slice(0, 3).map(v => num(v, 2)).join(", ") + " mm" +
    (seleccionable ? " · Haz clic en el plano para cambiar X e Y." : "") : "";
  dibujarPosicionIMU();
  if (grafico.video_xy?.length && !el("resultadoVideo").hidden && el("optica").open) {
    dibujarXY(el("trayVideo"), [[grafico.video_ref, "#83edcc"], [grafico.video_fk, "#ffc58e", [5,4]],
                               [grafico.video_xy.map(f => f.slice(1,3)), "#b5afff"],
                               [cerrarPoligono(grafico.video_esquinas?.map(e => e.xy_mm)), "#ff78a8", [3,3]]]);
    if (grafico.video_centrado && el("comparacionCentrada").open) {
      const {referencia, medido, encoders, esquinas} = grafico.video_centrado;
      dibujarXY(el("trayCentrada"), [[referencia, "#83edcc"], [encoders, "#ffc58e", [5,4]], [medido, "#b5afff"],
        [cerrarPoligono(esquinas), "#ff78a8", [3,3]]],
                null, "", true);
    }
  }
}

function mostrarPosicionIMU(datos, id) {
  el("compararIMU").hidden = !datos;
  el("datosPosicionIMU").hidden = !datos?.modos;
  el("avisoIMU").textContent = datos?.aviso || (datos && !datos.modos ?
    "Vuelve a abrir Pruebas DELTA para cargar los modos de filtrado." : "");
  if (!datos?.modos) return;
  const nombresIMU = {kalman:"Kalman original", filtrada:"Pasa-bajos y paradas", fusion:"Fusión IMU + encoders"};
  el("modoPosicionIMU").replaceChildren(...Object.keys(datos.modos).map(modo => new Option(nombresIMU[modo], modo)));
  el("modoPosicionIMU").value = datos.modos.filtrada ? "filtrada" : "kalman";
  el("curvaIMU").checked = false;
  el("opcionesAlineacion").hidden = !datos.video.length;
  el("centrarComparacion").checked = Boolean(datos.video.length);
  el("giroVideo").value = giroParaSuperponer(centrarCurva(datos.video),
    centrarCurva(datos.encoders.length ? datos.encoders : datos.referencia));
  el("muestraIMU").max = datos.modos.kalman.length-1;
  el("muestraIMU").value = 0;
  el("claveVideoIMU").hidden = !datos.video.length;
  el("claveVideoIMU").textContent = datos.etiqueta_video;
  if (el("claveEsquinasIMU")) el("claveEsquinasIMU").hidden = !datos.video_esquinas?.length;
  el("descargarIMU").href = url("/descarga", {id, archivo:"posicion_imu.csv"});
  el("descargarIMU").download = id + "_posicion_imu.csv";
  actualizarModoIMU();
}

function actualizarModoIMU() {
  const datos = grafico.inercial;
  if (!datos?.modos) return;
  const modo = el("modoPosicionIMU").value;
  const x = datos.modos[modo];
  const alcance = puntos => puntos.reduce((max, [a,b]) => Math.max(max, Math.hypot(a,b)), 0);
  const escalaXY = Math.max(10, alcance(datos.referencia), alcance(datos.encoders), alcance(datos.video));
  const derivaGrande = alcance(x.map(f => f.slice(1,3))) > 3*escalaXY;
  el("graficaDerivaIMU").dataset.separada = String(derivaGrande);
  const z = x.reduce(([min,max], f) => [Math.min(min,f[3]),Math.max(max,f[3])], [Infinity,-Infinity]);
  const descripcion = {
    kalman:"Kalman original usa reposo al inicio y al final.",
    filtrada:"Pasa-bajos de 6 Hz y velocidad cero en las paradas programadas. Usa solo aceleración y tiempos de parada.",
    fusion:"La aceleración predice y los encoders corrigen la posición. Esta curva comparte datos con los encoders."
  };
  el("avisoIMU").textContent = descripcion[modo] + " XYZ relativo al inicio. Rango Z estimado: " +
    num(z[1]-z[0], 1) + " mm. Rango Z programado: " + num(datos.amplitud_z_programada_mm, 1) + " mm. " +
    (derivaGrande ? "La estimación se muestra aparte por su escala." : "");
  const filas = Object.entries(datos.diferencias[modo]).map(([par, medida]) => {
    const li = document.createElement("li");
    li.textContent = par + (medida ? " · RMS " + num(medida.rms_mm, 2) + " mm · pico " +
      num(medida.pico_mm, 2) + " mm · " + medida.muestras + " muestras · " +
      medida.cobertura_s.map(t => num(t, 2)).join("–") + " s" : " · sin datos sincronizados");
    return li;
  });
  el("diferenciasIMU").replaceChildren(...filas);
  dibujarPosicionIMU();
}

function centroCurva(puntos) {
  if (!puntos.length) return [0,0];
  const ejes = [0,1].map(i => puntos.map(p => p[i]));
  return ejes.map(eje => (Math.min(...eje)+Math.max(...eje))/2);
}

function centrarCurva(puntos, [cx,cy] = centroCurva(puntos)) {
  return puntos.map(([x,y]) => [x-cx,y-cy]);
}

function cerrarPoligono(puntos) {
  return puntos?.length === 4 ? [...puntos, puntos[0]] : [];
}

function girarCurva(puntos, grados) {
  const a = grados*Math.PI/180;
  const c = Math.cos(a), s = Math.sin(a);
  return puntos.map(([x,y]) => [c*x-s*y,s*x+c*y]);
}

function diezmarCurva(puntos, maximo) {
  const paso = Math.max(1, Math.ceil(puntos.length/maximo));
  return puntos.filter((_, i) => i%paso === 0 || i === puntos.length-1);
}

function giroParaSuperponer(video, objetivo) {
  if (video.length < 3 || objetivo.length < 3) return 0;
  const contorno = diezmarCurva(objetivo, 90);
  const segmentos = contorno.slice(1).map(([x,y], i) => {
    const [u,v] = contorno[i];
    const dx=x-u, dy=y-v;
    return [u,v,dx,dy,dx*dx+dy*dy];
  }).filter(s => s[4] > 0);
  if (!segmentos.length) return 0;
  const muestras = diezmarCurva(video, 90);
  const error = giro => girarCurva(muestras, giro).reduce((total, [x,y]) => {
    let minimo = Infinity;
    for (const [u,v,dx,dy,largo] of segmentos) {
      const t = Math.max(0, Math.min(1, ((x-u)*dx+(y-v)*dy)/largo));
      minimo = Math.min(minimo, (x-u-t*dx)**2+(y-v-t*dy)**2);
    }
    return total+minimo;
  }, 0);
  let mejor = 0, menor = error(0);
  const probar = giro => {
    const candidato = error(giro);
    if (candidato < menor-1e-6) {
      menor = candidato;
      mejor = giro;
    }
  };
  for (let a = 5; a <= 180; a += 5) {
    probar(a);
    probar(-a);
  }
  const aproximado = mejor;
  for (let d = -4.5; d <= 4.5; d += .5) probar(aproximado+d);
  return ((mejor+180)%360+360)%360-180;
}

function dibujarPosicionIMU() {
  const datos = grafico.inercial;
  if (!el("compararIMU").open || !datos?.modos) return;
  const serieIMU = datos.modos[el("modoPosicionIMU").value];
  const indice = Number(el("muestraIMU").value);
  const [t,x,y,z] = serieIMU[indice];
  el("posMuestraIMU").textContent = "Muestra " + (indice+1) + " de " + serieIMU.length +
    " · t " + num(t, 3) + " s · X " + num(x, 2) + " · Y " + num(y, 2) + " · Z " + num(z, 2) + " mm";
  const visible = el("curvaIMU").checked;
  const panelDeriva = el("graficaDerivaIMU");
  const separada = panelDeriva.dataset.separada === "true";
  panelDeriva.hidden = !visible || !separada;
  const centrado = el("centrarComparacion").checked;
  const preparar = puntos => diezmarCurva(centrado ? centrarCurva(puntos) : puntos, 1200);
  const giro = Number(el("giroVideo").value);
  el("giroVideo").disabled = !centrado;
  el("anguloVideo").textContent = num(giro, 1) + "°";
  const video = preparar(datos.video);
  const esquinas = cerrarPoligono(datos.video_esquinas?.map(e => e.xy_mm));
  const poligonoVideo = centrado ? girarCurva(centrarCurva(esquinas, centroCurva(datos.video)), giro) : esquinas;
  const puntosIMU = visible ? serieIMU.map(f => f.slice(1,3)) : [];
  const imu = centrado ? centrarCurva(puntosIMU) : puntosIMU;
  dibujarXY(el("trayIMU"), [[preparar(datos.referencia), "#83edcc"], [preparar(datos.encoders), "#ffc58e", [5,4]],
    [centrado ? girarCurva(video, giro) : video, "#b5afff"],
    [poligonoVideo, "#ff78a8", [3,3]],
    [separada ? [] : diezmarCurva(imu, 1200), "#70ccff"],
    [visible && !separada ? [imu[indice]] : [], "#70ccff"]], null, "", centrado);
  if (!panelDeriva.hidden) {
    dibujarXY(el("trayDerivaIMU"), [[diezmarCurva(puntosIMU, 1200), "#70ccff"],
      [[puntosIMU[indice]], "#70ccff"]]);
  }
}

el("curvaIMU").closest("label").insertAdjacentHTML("beforebegin", `
  <div id="opcionesAlineacion" hidden>
    <label class="check"><input id="centrarComparacion" type="checkbox"> Superponer con los centros alineados</label>
    <label class="campo">Giro del video <output id="anguloVideo"></output>
      <input id="giroVideo" type="range" min="-180" max="180" step="0.5" value="0">
    </label>
  </div>
  <label class="campo">Estimación de posición<select id="modoPosicionIMU"></select></label>`);
el("curvaIMU").closest("label").insertAdjacentHTML("afterend", `
  <section id="graficaDerivaIMU" hidden>
    <h3>Estimación inercial XY</h3>
    <canvas id="trayDerivaIMU" aria-label="Estimación inercial XY en milímetros, relativa al inicio"></canvas>
  </section>`);
el("centrarComparacion").addEventListener("change", dibujarPosicionIMU);
el("giroVideo").addEventListener("input", dibujarPosicionIMU);
el("modoPosicionIMU").addEventListener("change", () => {
  el("curvaIMU").checked = true;
  actualizarModoIMU();
});
el("muestraIMU").addEventListener("input", dibujarPosicionIMU);
el("curvaIMU").addEventListener("change", dibujarPosicionIMU);
el("compararIMU").addEventListener("toggle", dibujarPosicionIMU);

function dibujarXY(c, series, ultima, texto = "", centroComun = false) {
  const dpi = window.devicePixelRatio || 1;
  const w = c.clientWidth, h = c.clientHeight;
  c.width = w*dpi; c.height = h*dpi;
  const ctx = c.getContext("2d");
  ctx.scale(dpi, dpi);
  const puntos = series.flatMap(([p]) => p || []);
  if (!puntos.length) {
    ctx.fillStyle = "#bac8cc";
    ctx.font = "14px system-ui";
    ctx.fillText(texto, 12, 28);
    return;
  }
  const xx = puntos.map(p => p[0]), yy = puntos.map(p => p[1]);
  const x0 = Math.min(...xx), x1 = Math.max(...xx), y0 = Math.min(...yy), y1 = Math.max(...yy);
  const margen = 32;
  const s = Math.min((w-2*margen)/Math.max(10, x1-x0), (h-2*margen)/Math.max(10, y1-y0));
  const x = v => w/2 + (v-(x0+x1)/2)*s;
  const y = v => h/2 - (v-(y0+y1)/2)*s;
  if (s <= 0) return;
  const paso = Math.max(1, 10**Math.ceil(Math.log10(32/s)));
  ctx.font = "11px system-ui"; ctx.fillStyle = "#bac8cc";
  ctx.strokeStyle = "#34434a"; ctx.lineWidth = 1;
  const centroX = (x0+x1)/2, centroY = (y0+y1)/2;
  for (let v = Math.ceil((centroX-w/(2*s))/paso)*paso; x(v) < w-12; v += paso) {
    ctx.beginPath(); ctx.moveTo(x(v), 0); ctx.lineTo(x(v), h-20); ctx.stroke();
    if (x(v) > 15) ctx.fillText(String(v), x(v)+3, h-5);
  }
  for (let v = Math.ceil((centroY-h/(2*s))/paso)*paso; y(v) > 12; v += paso) {
    if (y(v) > h-23) continue;
    ctx.beginPath(); ctx.moveTo(0, y(v)); ctx.lineTo(w, y(v)); ctx.stroke();
    ctx.fillText(String(v), 3, y(v)-3);
  }
  ctx.fillText("Y (mm) ↑", 6, 15); ctx.fillText("X (mm) →", w-60, h-24);
  for (const [p, color, trazos = []] of series) {
    if (!p?.length) continue;
    ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 1.4;
    ctx.setLineDash(trazos);
    ctx.beginPath(); ctx.moveTo(x(p[0][0]), y(p[0][1]));
    for (const [a, b] of p.slice(1)) ctx.lineTo(x(a), y(b));
    ctx.stroke();
    ctx.setLineDash([]);
    for (const [a, b] of (p.length < 40 ? p : p.slice(0, 1))) {
      ctx.beginPath(); ctx.arc(x(a), y(b), 2.4, 0, 2*Math.PI); ctx.fill();
    }
  }
  if (ultima) {
    ctx.fillStyle = "#ffc58e";
    ctx.beginPath();
    ctx.arc(x(ultima[0]), y(ultima[1]), 5, 0, 2*Math.PI);
    ctx.fill();
  }
  if (centroComun) {
    ctx.strokeStyle = "#eef4f5";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(x(0)-5, y(0)); ctx.lineTo(x(0)+5, y(0));
    ctx.moveTo(x(0), y(0)-5); ctx.lineTo(x(0), y(0)+5);
    ctx.stroke();
  }
  return (px, py) => [centroX+(px-w/2)/s, centroY-(py-h/2)/s];
}

function dibujarAceleracion(id, muestras, colores, magnitud = false) {
  const c = el(id), dpi = window.devicePixelRatio || 1;
  const w = c.clientWidth, h = c.clientHeight;
  c.width = w*dpi;
  c.height = h*dpi;
  const ctx = c.getContext("2d");
  ctx.scale(dpi, dpi);
  ctx.fillStyle = "#bac8cc";
  ctx.font = "11px system-ui";
  if (!muestras.length) {
    ctx.fillText(grafico.enVivo ? "Esperando el inicio del recorrido." : "La aceleración se muestra durante la pasada.",
      12, 24);
    return;
  }
  const ultimo = grafico.imu?.at(-1)?.[0] ?? muestras.at(-1)[0];
  const desde = grafico.enVivo ? Math.max(0, ultimo - 8) : 0;
  const hasta = Math.max(grafico.enVivo ? 8 : .1, ultimo);
  const pico = muestras.reduce((max, fila) =>
    colores.reduce((p, _, i) => Math.max(p, Math.abs(fila[i+1])), max), .05);
  const paso = 10 ** Math.floor(Math.log10(pico));
  const tope = Math.ceil(pico / paso) * paso;
  const izq = 47, der = w - 16, sup = 20, inf = h - 26;
  if (der <= izq || inf <= sup) return;
  const x = t => izq + (der-izq)*(t-desde)/(hasta-desde);
  const y = a => sup + (inf-sup)*(1-a/tope)/(magnitud ? 1 : 2);
  ctx.strokeStyle = "#34434a";
  ctx.textAlign = "right";
  for (const v of magnitud ? [tope, tope*.75, tope*.5, tope*.25, 0] : [tope, tope/2, 0, -tope/2, -tope]) {
    ctx.beginPath();
    ctx.moveTo(izq, y(v));
    ctx.lineTo(der, y(v));
    ctx.stroke();
    ctx.fillText(num(v, tope < 1 ? 2 : 1), izq-6, y(v)+4);
  }
  ctx.textAlign = "left";
  ctx.fillText("m/s²", 8, 12);
  ctx.textAlign = "center";
  for (let i = 0; i <= 4; i++) {
    const t = desde + (hasta-desde)*i/4;
    ctx.beginPath();
    ctx.moveTo(x(t), sup);
    ctx.lineTo(x(t), inf);
    ctx.stroke();
    ctx.fillText(num(t, 1), x(t), inf+16);
  }
  ctx.textAlign = "right";
  ctx.fillText("s", w-4, h-3);
  for (const [i, color] of colores.entries()) {
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.25;
    ctx.beginPath();
    ctx.moveTo(x(muestras[0][0]), y(muestras[0][i+1]));
    for (let j = 1; j < muestras.length; j++) {
      const [t] = muestras[j];
      if (magnitud && t-muestras[j-1][0] > .1) ctx.moveTo(x(t), y(muestras[j][i+1]));
      else ctx.lineTo(x(t), y(muestras[j][i+1]));
    }
    ctx.stroke();
  }
}
window.addEventListener("resize", dibujar);
el("optica").addEventListener("toggle", dibujar);
el("comparacionCentrada").addEventListener("toggle", dibujar);

function revisarOptica() {
  const r = seleccionado;
  const alturas = r?.trayectoria.vertices_mm.map(p => p[2]) || [];
  const habilitada = r && r.estado === "completo" && !r.simulacion && Math.max(...alturas)-Math.min(...alturas) < 1e-6;
  el("guardarOptica").disabled = !habilitada || marcas.length < 4 || muestras.length < 3;
  el("conteo").textContent = marcas.length + " marcas fijas · " + muestras.length + " fotogramas.";
  revisarVideo();
}
function revisarVideo() {
  const v = el("video");
  const procesando = Boolean(capturaVideo);
  const disponible = !ocupado && !guardandoVideo && seleccionado?.estado === "completo";
  el("seguirVideo").disabled = !disponible || procesando || v.readyState < 2 || !v.paused || v.seeking || v.ended;
  el("detenerVideo").disabled = !procesando;
  el("guardarVideo").disabled = !disponible || procesando || puntosVideo.length < 3;
}

function finalizarVideo(texto, error = false) {
  if (!capturaVideo) return;
  const v = el("video");
  v.cancelVideoFrameCallback(capturaVideo.callback);
  capturaVideo = null;
  v.pause();
  if (texto) mensaje("estadoVideo", texto, error);
  controles();
}

el("seguirVideo").onclick = async () => {
  const v = el("video");
  if (typeof v.requestVideoFrameCallback !== "function") {
    return mensaje("estadoVideo", "Abre el visor en Chromium para seguir el video.", true);
  }
  inicioVideo = v.currentTime;
  cuadradosVideo = [];
  puntosVideo = [];
  descartadosVideo = 0;
  pixel = null;
  const seguidor = new SeguidorPunto();
  let marca, anterior;
  const captura = {callback:0, ultimoTiempo:-Infinity, cuadrados:0, sinCuadrado:0};
  capturaVideo = captura;
  function cuadro(_, meta) {
    if (capturaVideo !== captura) return;
    const t = meta.mediaTime;
    if (t > captura.ultimoTiempo) {
      captura.ultimoTiempo = t;
      let zona;
      if (marca && captura.sinCuadrado < 2) {
        const [x, y] = marca.centro;
        const [ax, ay] = anterior?.centro || marca.centro;
        const dx = x-ax, dy = y-ay;
        zona = {x:x+dx, y:y+dy, diametro:marca.diametro,
          radio:Math.max(32, marca.diametro*24, Math.hypot(dx,dy)*2.5)};
      }
      const encontrada = detectarCuadrado(v, zona);
      if (encontrada) {
        anterior = marca;
        marca = encontrada;
        captura.cuadrados++;
        captura.sinCuadrado = 0;
      } else {
        captura.sinCuadrado++;
      }
      const punto = encontrada
        ? seguidor.detectar(v, ...encontrada.centro, encontrada.diametro) : null;
      if (punto) {
        puntosVideo.push([t, ...punto]);
        cuadradosVideo.push(encontrada.esquinas);
      } else {
        descartadosVideo++;
      }
      mensaje("estadoVideo", "Cuadrado: " + captura.cuadrados + " · Punto medido: " + puntosVideo.length +
        " · Descartados: " + descartadosVideo + " · " + num(t, 2) + " s");
      if (puntosVideo.length >= 6000) return finalizarVideo("Se alcanzó el límite de 6000 fotogramas. Guarda el tramo procesado.");
    }
    captura.callback = v.requestVideoFrameCallback(cuadro);
  }
  captura.callback = v.requestVideoFrameCallback(cuadro);
  mensaje("estadoVideo", "Buscando el cuadrado…");
  controles();
  try {
    await v.play();
  } catch (e) {
    finalizarVideo(e.message, true);
  }
};
el("detenerVideo").onclick = () => finalizarVideo("Seguimiento detenido. Puedes guardar el tramo detectado.");
el("video").addEventListener("loadeddata", revisarVideo);
el("video").addEventListener("seeked", revisarVideo);
el("video").addEventListener("play", revisarVideo);
el("video").addEventListener("pause", () => {
  if (el("video").ended) return;
  finalizarVideo("Seguimiento detenido. Puedes guardar el tramo detectado.");
  revisarVideo();
});
el("video").addEventListener("ended", () => {
  const cuadrados = capturaVideo?.cuadrados;
  if (!capturaVideo) return;
  const conteo = "Cuadrado: " + cuadrados + " · Punto medido: " + puntosVideo.length +
    " · Descartados: " + descartadosVideo + ".";
  finalizarVideo(conteo + (puntosVideo.length >= 3 ? " Puedes guardar la trayectoria." :
    " Se requieren al menos tres mediciones del punto."), puntosVideo.length < 3);
});
el("video").addEventListener("seeking", () => {
  pixel = null;
  finalizarVideo("El tiempo del video cambió. Puedes guardar el tramo detectado.");
  revisarVideo();
});
el("guardarVideo").onclick = async () => {
  guardandoVideo = true;
  revisarVideo();
  const id = seleccionado.id;
  try {
    await api("/video-xy", {id, cuadrados:cuadradosVideo, muestras:puntosVideo, video_t0_s:inicioVideo,
      fotogramas_descartados:descartadosVideo,
      video:el("videoArchivo").files[0]?.name});
    if (seleccionado?.id === id) {
      await mostrar(id);
      mensaje("estadoVideo", "Trayectoria guardada en la pasada.");
    }
  } catch (e) {
    mensaje("estadoVideo", e.message, true);
  } finally {
    guardandoVideo = false;
    revisarVideo();
  }
};

function reiniciarOptica() {
  finalizarVideo();
  cuadradosVideo = [];
  puntosVideo = [];
  marcas = []; muestras = []; cambios = []; pixel = null;
  el("pixel").textContent = "Haz clic sobre el video para marcar un píxel.";
  mensaje("optEstado", "");
  mensaje("estadoVideo", "");
}
el("videoArchivo").onchange = e => {
  const archivo = e.target.files[0];
  if (archivoURL) URL.revokeObjectURL(archivoURL);
  archivoURL = archivo ? URL.createObjectURL(archivo) : null;
  if (archivoURL) el("video").src = archivoURL;
  else { el("video").removeAttribute("src"); el("video").load(); }
  reiniciarOptica();
  revisarOptica();
};
el("video").addEventListener("click", e => {
  const v = el("video");
  if (!v.paused || !v.videoWidth || v.seeking) return;
  const rect = v.getBoundingClientRect();
  const s = Math.min(rect.width/v.videoWidth, rect.height/v.videoHeight);
  const u = (e.clientX-rect.left-(rect.width-s*v.videoWidth)/2)/s;
  const y = (e.clientY-rect.top-(rect.height-s*v.videoHeight)/2)/s;
  if (u < 0 || y < 0 || u >= v.videoWidth || y >= v.videoHeight) return;
  pixel = [u, y, v.currentTime];
  revisarVideo();
  el("pixel").textContent = "Píxel (" + num(u, 1) + ", " + num(y, 1) + ") · " + num(v.currentTime) + " s";
});
function moverVideo(dt) {
  const v = el("video");
  if (!Number.isFinite(v.duration)) return;
  v.pause(); v.currentTime = Math.max(0, Math.min(v.duration, v.currentTime+dt));
  pixel = null;
  revisarVideo();
}
el("retroceder").onclick = () => moverVideo(-.033);
el("avanzar").onclick = () => moverVideo(.033);
el("calib").onclick = () => {
  const x = el("marcaX").valueAsNumber, y = el("marcaY").valueAsNumber;
  if (!pixel || !Number.isFinite(x) || !Number.isFinite(y)) return mensaje("optEstado", "Marca el píxel e ingresa su X y su Y.", true);
  marcas.push([...pixel.slice(0, 2), x, y]);
  cambios.push(marcas); pixel = null; revisarOptica();
  mensaje("optEstado", "Marca fija registrada.");
};
el("muestra").onclick = () => {
  if (!pixel) return mensaje("optEstado", "Pausa el video y marca el centro del identificador del efector.", true);
  if (muestras.some(m => m[0] === pixel[2])) return mensaje("optEstado", "Ya existe una posición en ese instante.", true);
  muestras.push([pixel[2], ...pixel.slice(0, 2)]);
  cambios.push(muestras); pixel = null; revisarOptica();
  mensaje("optEstado", "Posición registrada.");
};
el("deshacer").onclick = () => { cambios.pop()?.pop(); revisarOptica(); };
el("guardarOptica").onclick = async () => {
  const tiempo = el("videoT0").valueAsNumber;
  if (!Number.isFinite(tiempo) || tiempo < 0 || !el("sync").value.trim()) {
    return mensaje("optEstado", "Escribe el instante t = 0 dentro del video y cómo lo sincronizaste.", true);
  }
  try {
    const id = seleccionado.id;
    const r = await api("/optica", {id, calibracion:marcas, muestras, video_t0_s:tiempo,
      video:el("videoArchivo").files[0]?.name, sincronizacion:el("sync").value.trim()});
    await mostrar(id);
    mensaje("optEstado", "Guardado · error XY RMS " + num(r.rms_mm) + " mm · residual de calibración " +
      num(r.calibracion_mm.rms_mm) + " mm.");
  } catch (e) { mensaje("optEstado", e.message, true); }
};

actualizarEtiquetaTamano();
mostrarAjustes();
dibujar();
controles();
refrescar();
