# Tanques Acoplados — Modelagem, Identificação e Controle

Projeto acadêmico desenvolvido na **Universidade Federal Rural de Pernambuco (UFRPE) – Unidade Acadêmica de Belo Jardim (UABJ)**, Pernambuco, Brasil.

O trabalho cobre todo o ciclo de um problema de controle aplicado a um sistema de **dois tanques acoplados acionados por bombas**:

1. **Modelagem fenomenológica**: obtenção do modelo a partir das leis físicas (balanço de massa e Torricelli).
2. **Identificação de sistemas**: estimação das funções de transferência pelo **método dos Mínimos Quadrados (MQ)**, a partir de dados de ensaio.
3. **Validação**: comparação entre o modelo identificado, o modelo fenomenológico, os **dados de campo** e as simulações no **Simulink**.
4. **Projeto de controle**: síntese e teste dos controladores de nível sobre os modelos validados.

---

## O sistema de tanques acoplados

O processo tem dois tanques cilíndricos ligados entre si por uma tubulação com válvula. Cada tanque recebe água de uma **bomba** controlada por tensão. A água passa do tanque 1 para o tanque 2 pela tubulação de acoplamento e sai do tanque 2 por um orifício de descarga para o reservatório. O nível de cada tanque é medido por um sensor.

```
     Bomba 1                     Bomba 2
       │ q1 = k1·u1                │ q2 = k2·u2
       ▼                           ▼
   ┌────────┐                 ┌────────┐
   │        │                 │        │
   │   h1   │                 │   h2   │
   │        │    q12          │        │
   │        ├────[válvula]───►│        │
   └────────┘                 └───┬────┘
                                  │ q_out
                                  ▼
                             Reservatório
```

- **Entradas:** tensões das bombas `u1` e `u2`
- **Saídas:** níveis `h1` e `h2`
- **Acoplamento:** a vazão entre os tanques depende da diferença de nível `h1 − h2`. Por isso, mexer em uma bomba altera os dois níveis, e o sistema é **multivariável (2×2)**.

### Modelo fenomenológico

Pelo balanço de massa em cada tanque e pela equação de Torricelli para as vazões pelos orifícios:

```
A1 · dh1/dt = k1·u1 − a12·sgn(h1 − h2)·√(2g·|h1 − h2|)

A2 · dh2/dt = k2·u2 + a12·sgn(h1 − h2)·√(2g·|h1 − h2|) − a2·√(2g·h2)
```

onde `A1`, `A2` são as áreas das seções dos tanques, `a12` e `a2` as áreas efetivas dos orifícios (acoplamento e descarga), `k1`, `k2` os ganhos das bombas e `g` a aceleração da gravidade.

O modelo é **não linear** por causa da raiz quadrada. Para projetar os controladores, ele é **linearizado em torno de um ponto de operação** (`h1₀`, `h2₀`, `u1₀`, `u2₀`), o que dá uma matriz de funções de transferência:

```
┌ H1(s) ┐   ┌ G11(s)  G12(s) ┐ ┌ U1(s) ┐
│       │ = │                │ │       │
└ H2(s) ┘   └ G21(s)  G22(s) ┘ └ U2(s) ┘
```

### Identificação por Mínimos Quadrados

Com dados de entrada e saída coletados na planta (degraus ou sinais de excitação nas bombas), cada função de transferência é estimada por um modelo discreto do tipo ARX:

```
y(k) = −a1·y(k−1) − … − an·y(k−n) + b1·u(k−1) + … + bm·u(k−m)
```

Os parâmetros saem da solução de Mínimos Quadrados:

```
θ̂ = (Φᵀ Φ)⁻¹ Φᵀ Y
```

em que `Φ` é a matriz de regressores montada com as amostras passadas e `Y` é o vetor de saídas medidas. Os modelos discretos são depois convertidos para tempo contínuo e comparados com o modelo fenomenológico linearizado.

### Validação

Os modelos são validados de três formas:

- **Dados de campo:** a resposta simulada é comparada com ensaios reais que não foram usados na identificação.
- **Simulink:** o modelo não linear completo é implementado para checar o comportamento fora do ponto de operação.
- **Métricas de erro:** por exemplo, erro quadrático médio e índice de ajuste (FIT) entre medido e simulado.

### Controle

Com os modelos validados, são projetados e testados controladores de nível para os dois tanques. O desempenho é avaliado em simulação (Simulink) e, quando possível, na planta real: seguimento de referência, rejeição de perturbação e efeito do acoplamento entre as malhas.

---

## Requisitos

- MATLAB
- Simulink
- Control System Toolbox
- System Identification Toolbox (opcional, apenas para comparar com a implementação própria de MQ)

## Como usar

1. Clone o repositório:
   ```bash
   git clone https://github.com/deborahleal/Tanques_acoplados.git
   ```
2. Abra a pasta no MATLAB.
3. Rode os scripts na ordem: modelagem → identificação → validação → controle.
4. Abra os arquivos `.slx` para as simulações no Simulink.

> Os códigos são escritos de forma genérica: parâmetros físicos, ponto de operação e dados de ensaio ficam em variáveis no início dos scripts e podem ser trocados para outras plantas.

---

## Autoria

**Deborah Camilly Barbosa Leal Silva**
Engenharia da Computação — UFRPE / UABJ
