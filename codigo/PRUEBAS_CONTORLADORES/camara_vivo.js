"use strict";

class CamaraEnVivo {
  constructor(video, lienzo, informar, entregar) {
    this.video = video;
    this.lienzo = lienzo;
    this.informar = informar;
    this.entregar = entregar;
    this.puntos = [];
    this.seguidor = new SeguidorPunto();
  }

  get lista() {
    return Boolean(this.flujo?.getVideoTracks().some(p => p.readyState === "live") &&
      this.video.readyState >= 2 && !this.video.paused);
  }

  async flujoCelular(url) {
    const canvas = document.createElement("canvas");
    const ctx = canvas.getContext("2d");
    const cancelacion = new AbortController();
    this.cancelarCelular = cancelacion;
    const leer = async () => {
      const respuesta = await fetch(url, {signal:cancelacion.signal});
      if (!respuesta.ok) throw new Error("Revisa que IP Webcam esté activo y conectado a DELTA-ROBOT.");
      return createImageBitmap(await respuesta.blob());
    };
    const pintar = imagen => {
      ctx.drawImage(imagen, 0, 0);
      imagen.close();
    };
    const primera = await leer();
    canvas.width = primera.width;
    canvas.height = primera.height;
    pintar(primera);
    const flujo = canvas.captureStream(0);
    const pista = flujo.getVideoTracks()[0];
    const actualizar = async () => {
      try {
        while (!cancelacion.signal.aborted) {
          const imagen = await leer();
          pintar(imagen);
          pista.requestFrame();
          await new Promise(resolver => setTimeout(resolver, 50));
        }
      } catch (e) {
        if (cancelacion.signal.aborted) return;
        this.detener();
        this.cerrar();
        this.informar("Se perdió la conexión con la cámara del celular.", true);
      }
    };
    this.actualizarCelular = actualizar;
    return flujo;
  }

  async abrir(urlCelular) {
    if (!urlCelular && (!window.isSecureContext || !navigator.mediaDevices?.getUserMedia)) {
      throw new Error("Abre el banco desde la dirección local de la Raspberry Pi para acceder a la cámara.");
    }
    if (typeof MediaRecorder === "undefined" || !MediaRecorder.isTypeSupported("video/webm") ||
        typeof this.video.requestVideoFrameCallback !== "function") {
      throw new Error("Abre el banco en Chromium para grabar desde la cámara.");
    }
    try {
      this.flujo = urlCelular ? await this.flujoCelular(urlCelular) :
        await navigator.mediaDevices.getUserMedia({
          audio: false,
          video: {
            width: { ideal: 1920 },
            height: { ideal: 1080 },
            frameRate: { ideal: 30 }
          }
        });
      this.video.srcObject = this.flujo;
      const reproduccion = this.video.play();
      this.actualizarCelular?.();
      await reproduccion;
    } catch (e) {
      this.cerrar();
      throw e;
    }
    const flujo = this.flujo;
    flujo.getVideoTracks()[0].addEventListener("ended", () => {
      if (this.flujo !== flujo) return;
      this.detener();
      this.cerrar();
      this.informar("Se perdió la cámara. Se guardará la parte que alcanzó a grabarse.", true);
    });
    this.puntos = [];
    this.marca = null;
    this.perdidos = 0;
    let ultimaBusquedaCompleta = -Infinity;
    const cuadro = (ahora) => {
      if (this.flujo !== flujo) return;
      const seguimientoLocal = this.marca && this.perdidos < 2;
      if (seguimientoLocal || ahora-ultimaBusquedaCompleta >= 95) {
        if (!seguimientoLocal) ultimaBusquedaCompleta = ahora;
        this.medir(ahora);
      }
      this.callback = this.video.requestVideoFrameCallback(cuadro);
    };
    this.callback = this.video.requestVideoFrameCallback(cuadro);
  }

  medir(t) {
    const v = this.video;
    if (!v.videoWidth || !v.videoHeight) return;
    const lienzo = this.lienzo;
    if (lienzo.width !== v.videoWidth || lienzo.height !== v.videoHeight) {
      lienzo.width = v.videoWidth;
      lienzo.height = v.videoHeight;
    }
    const zona = this.marca && this.perdidos < 2 ? {
      x:this.marca.centro[0], y:this.marca.centro[1], diametro:this.marca.diametro,
      radio: this.perdidos ? Math.max(45, this.marca.diametro*27) :
        Math.max(30, this.marca.diametro*15)
    } : undefined;
    const marca = detectarCuadrado(v, zona);
    this.perdidos = marca ? 0 : this.perdidos+1;
    if (marca) this.marca = marca;
    const punto = marca ? this.seguidor.detectar(v, ...marca.centro, marca.diametro) : null;
    const sesion = this.grabacion;
    if (sesion && t >= sesion.inicio && sesion.fotogramas.length < 6000) {
      sesion.fotogramas.push(punto ? [(t-sesion.inicio)/1000, punto, marca.esquinas] :
        [(t-sesion.inicio)/1000]);
      if (punto && t >= sesion.trazarDesde) {
        this.puntos.push({punto, t, reinicio:this.sinPunto});
      }
    }
    this.sinPunto = !punto;
    const ctx = lienzo.getContext("2d");
    ctx.clearRect(0, 0, lienzo.width, lienzo.height);
    ctx.strokeStyle = "#70eeff";
    ctx.lineWidth = 2;
    ctx.beginPath();
    for (const [i, muestra] of this.puntos.entries()) {
      if (i === 0 || muestra.reinicio || muestra.t-this.puntos[i-1].t > 350) ctx.moveTo(...muestra.punto);
      else ctx.lineTo(...muestra.punto);
    }
    ctx.stroke();
    if (marca) {
      ctx.strokeStyle = "#ffdd60";
      ctx.beginPath();
      ctx.moveTo(...marca.esquinas[0]);
      for (const esquina of marca.esquinas.slice(1)) ctx.lineTo(...esquina);
      ctx.closePath();
      ctx.stroke();
    }
    if (punto) {
      ctx.fillStyle = "#70eeff";
      ctx.beginPath();
      ctx.arc(...punto, 3, 0, Math.PI*2);
      ctx.fill();
    }
    const medida = punto ? "Punto detectado" : marca ? "Cuadrado visible, buscando el punto" : "Buscando marcador";
    this.informar(this.grabacion ? "Grabando · " + medida + " · " + this.puntos.length + " muestras" : medida);
  }

  iniciar(offsetReloj) {
    if (!this.lista || this.grabacion) throw new Error("La cámara todavía no está lista para grabar.");
    const recorder = new MediaRecorder(this.flujo, {mimeType:"video/webm", videoBitsPerSecond:2000000});
    const sesion = {recorder, bloques:[], bytes:0, fotogramas:[], trazarDesde:Infinity, id:null,
      resolucion:[this.video.videoWidth, this.video.videoHeight]};
    recorder.ondataavailable = e => {
      if (!e.data.size) return;
      if (sesion.bytes+e.data.size > 96*1024*1024) {
        sesion.error = "Se alcanzó el límite de la grabación.";
        this.detener();
        return;
      }
      sesion.bytes += e.data.size;
      sesion.bloques.push(e.data);
    };
    recorder.onerror = () => { sesion.error = "La cámara interrumpió la grabación."; };
    recorder.onstop = () => {
      this.grabacion = null;
      this.entregar(sesion, new Blob(sesion.bloques, {type:"video/webm"}));
    };
    sesion.inicio = performance.now();
    sesion.inicioUnix = (performance.timeOrigin+sesion.inicio+offsetReloj)/1000;
    recorder.start(1000);
    this.puntos = [];
    this.grabacion = sesion;
    return sesion;
  }

  detener() {
    const recorder = this.grabacion?.recorder;
    if (recorder && recorder.state !== "inactive") recorder.stop();
  }

  cerrar() {
    this.cancelarCelular?.abort();
    this.cancelarCelular = null;
    this.actualizarCelular = null;
    if (this.callback != null) this.video.cancelVideoFrameCallback(this.callback);
    this.flujo?.getTracks().forEach(t => t.stop());
    this.flujo = null;
    this.video.srcObject = null;
  }
}
