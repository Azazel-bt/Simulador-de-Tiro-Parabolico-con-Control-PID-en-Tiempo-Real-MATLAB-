# 🎯 Simulador de Tiro Parabólico con Control PID en Tiempo Real (MATLAB)

Un simulador interactivo desarrollado en MATLAB que implementa un controlador **PID (Proporcional-Integral-Derivativo)** para corregir automáticamente el ángulo de disparo de un cañón y acertar a un objetivo móvil configurado por el usuario en tiempo real.

<p align="center">
  <img width="700" alt="Vista previa del simulador" src="assets/preview.gif" />
  <br>
  <em>Simulación interactiva con ajuste automático de ángulo y panel de control PID.</em>
</p>

---

## 🚀 Características Principal

* **Interactividad Dinámica:** Haz clic en cualquier parte del campo de tiro para reubicar el blanco ($X, Y$); el controlador PID ajustará el cañón automáticamente.
* **Control en Tiempo Real:** Visualiza la corrección del ángulo $\theta$ e impacto tiro a tiro.
* **Física y Control Configurable:**
  * Modifica la **velocidad inicial** ($v_0$) y la **gravedad** ($g$) en caliente.
  * Ajusta las ganancias del controlador ($K_p$, $K_i$, $K_d$) desde el panel lateral.
* **Indicador de Error Dinámico:** Muestra el error de impacto en metros y cambia a color verde cuando el proyectil acierta dentro de la tolerancia ($< 0.5\text{ m}$).
* **Mecanismo Anti-Windup:** Reinicia el error acumulado al cambiar de blanco o parámetros para evitar oscilaciones instables.

---

## 🧮 Modelo Matemático

### 1. Física del Movimiento
Las ecuaciones de movimiento para el proyectil bajo la influencia de la gravedad $g$ son:

$$x(t) = v_0 \cdot \cos(\theta) \cdot t$$

$$y(t) = v_0 \cdot \sin(\theta) \cdot t - \frac{1}{2}g t^2$$

### 2. Algoritmo de Control PID
El error de posición vertical $e(t)$ en la coordenada $x$ del blanco determina la corrección del ángulo en el siguiente disparo:

$$u_{PID}(t) = K_p \cdot e(t) + K_i \int e(t)dt + K_d \frac{de(t)}{dt}$$

$$\theta_{k+1} = \theta_k + u_{PID}(t)$$

---

## 💻 Requisitos e Instalación

### Requisitos
* **MATLAB** R2020a o superior (no requiere toolboxes adicionales).

### Ejecución
1. Clona este repositorio:
   ```bash
   git clone [https://github.com/TU_USUARIO/matlab-pid-ballistic-simulator.git](https://github.com/TU_USUARIO/matlab-pid-ballistic-simulator.git)
