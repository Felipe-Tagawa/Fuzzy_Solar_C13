# Controle Fuzzy-PD para Orientação de Painel Solar

Projeto de um sistema de controle em malha fechada utilizando lógica Fuzzy-PD para o posicionamento angular de um painel fotovoltaico de eixo único.

## 4.1 Escolha da Aplicação

Um rastreador solar de eixo único ajusta a inclinação de um módulo fotovoltaico ao longo do dia para acompanhar o movimento aparente do Sol no sentido Leste–Oeste (0° a 180°). Em instalações fixas, a incidência perpendicular ocorre apenas durante uma fração do dia, o que limita o aproveitamento energético. O alinhamento contínuo com o ângulo de referência busca maximizar a captação de irradiância direta.

O posicionamento da estrutura configura um problema clássico de controle em malha fechada. Devido à massa do painel e à redução do atuador linear, o conjunto apresenta inércia mecânica e não responde instantaneamente ao comando: acionamentos excessivos tendem a gerar sobressinal e oscilações, enquanto esforços baixos tornam a acomodação lenta. Como o equipamento opera exposto ao tempo, perturbações como rajadas de vento e variações de atrito desviariam a posição em malha aberta. A lógica fuzzy foi escolhida por lidar bem com não linearidades difíceis de modelar com exatidão, traduzindo o comportamento desejado em regras linguísticas.

**Sensores, atuadores e variáveis.** O ângulo do painel é medido por um inclinômetro instalado no eixo de rotação; o atuador é um atuador elétrico linear com redução, acionado por um sinal PWM. A variável regulada é o ângulo de inclinação (θ), a variável manipulada é o acionamento do atuador (*u*) e as principais perturbações são o vento e o atrito no eixo.

**Por que é um problema de controle.** O painel precisa acompanhar uma referência que muda ao longo do dia, possui inércia e sofre perturbações externas. Sem realimentação, o ângulo se afastaria do alvo; com ela, a posição medida é comparada à referência e o atuador é comandado para corrigir o erro.

## 4.2 Estudo do Sistema


| Elemento | Descrição | Faixa de Operação |
| :--- | :--- | :--- |
| Variável controlada (θ) | Ângulo de inclinação do painel solar | $0^\circ$ a $180^\circ$ |
| Variável manipulada (u) | Sinal de acionamento do atuador (PWM) | $0\%$ a $100\%$ |
| Referência (SP) | Ângulos alvo (manhã, meio-dia e tarde) | $30^\circ$, $90^\circ$ e $150^\circ$ |
| Sensor | Inclinômetro no eixo de rotação | $0^\circ$ a $180^\circ$ |
| Atuador | Atuador elétrico linear | $0\%$ a $100\%$ |
| Perturbação (d) | Rajadas de vento, clima e atrito no eixo | $1^\circ/\mathrm{passo}$ |

![Diagrama de blocos da malha de controle](analise/fig_diagrama_blocos.png)

## 4.3 Set Points

Foram definidos três pontos de operação que cobrem valores baixos, médios e altos da faixa de 0° a 180° do painel, correspondendo à posição aparente do Sol pela manhã, ao meio-dia e à tarde:

| Set point | Ângulo | Faixa | Atuação necessária em regime (com $d = 1^\circ$) |
| :--- | :---: | :--- | :---: |
| SP1 | $30^\circ$ | Baixa (manhã) | $20\%$ |
| SP2 | $90^\circ$ | Média (meio-dia) | $50\%$ |
| SP3 | $150^\circ$ | Alta (tarde) | $80\%$ |

O SP2 coincide com o ponto médio usado na calibração da planta (seção 4.8), e SP1 e SP3 ficam simétricos em relação a ele. Assim, o controlador é avaliado no ponto de projeto e nos dois extremos da faixa, onde a atuação exigida se aproxima dos limites de 0% e 100%.

## 4.4 Projeto do Controlador Fuzzy-PD

O controlador utiliza duas entradas — erro ($\varepsilon$) e variação do erro ($\Delta\varepsilon$) — e gera o sinal de atuação ($u$) de 0% a 100%.

- **Erro:** $\varepsilon = PV - SP = \theta_{\mathrm{atual}} - \theta_{\mathrm{ref}}$
- **Variação do erro:** $\Delta\varepsilon = \varepsilon_{\mathrm{atual}} - \varepsilon_{\mathrm{anterior}}$ (para um *set point* fixo, equivale a $\theta[k] - \theta[k-1]$)

## 4.5 Fuzzificação

### Universo de Discurso e Tolerância do Erro

Os limites teóricos do erro são obtidos por $\varepsilon_{\max} = PV_{\max} - SP_{\min}$ e $\varepsilon_{\min} = PV_{\min} - SP_{\max}$. Considerando a faixa completa de operação do painel (0° a 180°), o universo de discurso do erro foi definido em $[-180^\circ, +180^\circ]$.

A tolerância angular foi inicialmente adotada como meta de projeto em $\varepsilon_{\mathrm{tol}} = \pm 2^\circ$. Pela relação do cosseno aplicada à irradiância direta em módulos fotovoltaicos planos (Duffie & Beckman, 2013), um desalinhamento de 2° produz perda óptica inferior a 0,07% ($\cos(2^\circ) \approx 0,9994$), preservando a eficiência de geração sem submeter o atuador a acionamentos constantes por desvios desprezíveis.

Cabe destacar que **o valor $\pm 2^\circ$ não é fixo nem imposto pela referência bibliográfica** — a referência fornece apenas a lei do cosseno para quantificar a perda óptica em qualquer ângulo de desalinhamento. Na prática, a escolha de $\pm 2^\circ$ gerou um problema de estabilidade quando usada diretamente nas funções de pertinência (levando a oscilações sustentadas, conforme detalhado na seção *Funções de Pertinência*), o que exigiu alterar a sintonia do controlador para $\pm 5^\circ$. Como meta de desempenho em regime permanente, os resultados da seção 4.10 mostram que $\pm 2^\circ$ é atendida apenas em SP2 (90°), enquanto SP1 e SP3 estacionam com erro de regime de $\pm 6{,}79^\circ$.

### Universo de Discurso e Tolerância da Variação do Erro

Para um *set point* constante, subtraindo $\theta[k-1]$ da equação calibrada da planta, obtém-se a variação angular por passo:

$$
\Delta\varepsilon = \theta[k] - \theta[k-1] = -0,1 \cdot \theta[k-1] + 0,2 \cdot u[k] - d
$$

Avaliando os limites físicos de operação:

- **Maior subida possível:** com $\theta[k-1] = 0^\circ$, $u[k] = 100\%$ e $d = 0^\circ$, tem-se $\Delta\varepsilon_{\max} = +20^\circ$.
- **Maior queda possível:** com $\theta[k-1] = 180^\circ$, $u[k] = 0\%$ e $d = 1^\circ$, tem-se $\Delta\varepsilon_{\min} = -19^\circ$.

Para manter a simetria do universo de discurso com margem para rajadas mais fortes, adotou-se o intervalo $[-20^\circ, +20^\circ]$. A tolerância da variação do erro foi definida em $\Delta\varepsilon_{\mathrm{tol}} = \pm 0,2^\circ$ com base em dois critérios: pela própria sensibilidade da planta ($b = 0,2^\circ/\%$), um ajuste mínimo de 1% no sinal de controle produz uma variação angular de $0,2^\circ$ por passo; e, do ponto de vista de instrumentação, inclinômetros MEMS de 10 bits operando em $\pm 2g$ (sensibilidade de $3,9\text{ mg/LSB}$) apresentam resolução angular próxima de $\arcsin(0,0039) \approx 0,22^\circ$ (Fisher, 2010), evitando que variações de quantização do sensor disparem correções desnecessárias.

### Funções de Pertinência

As entradas são mapeadas em cinco conjuntos linguísticos (`MN`, `PN`, `ZE`, `PP` e `MP`) e a saída utiliza cinco funções triangulares distribuídas uniformemente entre 0% e 100% (`MB`, `B`, `M`, `A` e `MA`).

Na validação em malha fechada discreta, constatou-se que utilizar diretamente as tolerâncias físicas ($\pm 2^\circ$ e $\pm 0{,}2^\circ$) como largura das funções centrais gera ganho proporcional local elevado ($K_p = 25\%/2^\circ = 12{,}5\%/^\circ \Rightarrow b \cdot K_p = 2{,}5 > 1{,}9$) e saturação imediata de $\Delta\varepsilon$, levando o sistema a oscilações sustentadas (ciclo limite). Para garantir estabilidade e amortecimento na planta discreta ($\theta[k] = 0{,}9\,\theta[k-1] + 0{,}2\,u[k] - d$), as funções de pertinência das entradas foram sintonizadas para largura central de $\pm 5^\circ$ no erro ($b \cdot K_p = 1{,}0$) e distribuição uniforme em $[-20^\circ, +20^\circ]$ na variação do erro:

- **Erro ($\varepsilon \in [-180^\circ, +180^\circ]$):**
  - `MN` (trapezoidal): $[-180,\ -180,\ -10,\ -5]$
  - `PN` (triangular): $[-10,\ -5,\ 0]$
  - `ZE` (triangular): $[-5,\ 0,\ 5]$
  - `PP` (triangular): $[0,\ 5,\ 10]$
  - `MP` (trapezoidal): $[5,\ 10,\ 180,\ 180]$
- **Variação do erro ($\Delta\varepsilon \in [-20^\circ, +20^\circ]$):**
  - `MN` (triangular): $[-20,\ -20,\ -10]$
  - `PN` (triangular): $[-20,\ -10,\ 0]$
  - `ZE` (triangular): $[-10,\ 0,\ 10]$
  - `PP` (triangular): $[0,\ 10,\ 20]$
  - `MP` (triangular): $[10,\ 20,\ 20]$
- **Atuação ($u \in [0\%, 100\%]$):**
  - `MB` (triangular): $[0,\ 0,\ 25]$
  - `B` (triangular): $[0,\ 25,\ 50]$
  - `M` (triangular): $[25,\ 50,\ 75]$
  - `A` (triangular): $[50,\ 75,\ 100]$
  - `MA` (triangular): $[75,\ 100,\ 100]$

![Funções de pertinência de erro, variação do erro e atuação](analise/fig_funcoes_pertinencia.png)

## 4.6 Base de Regras


A base de regras relaciona o erro ($\varepsilon$) e a variação do erro ($\Delta\varepsilon$) para determinar o nível de atuação ($u$), empregando o operador mínimo (lógica E) na combinação dos antecedentes e o operador máximo (lógica OU) na agregação das regras ativadas.

| $\varepsilon \setminus \Delta\varepsilon$ | MN | PN | ZE | PP | MP |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **MN** | MA | MA | MA | A | M |
| **PN** | MA | MA | A | M | B |
| **ZE** | MA | A | M | B | MB |
| **PP** | A | M | B | MB | MB |
| **MP** | M | B | MB | MB | MB |

A matriz segue uma simetria em torno da diagonal secundária: quanto maior o erro e a tendência de afastamento do alvo, maior a atuação, e quanto mais o painel se aproxima do alvo, menor a atuação.

- **Erro negativo e variação negativa ($\varepsilon < 0$, $\Delta\varepsilon < 0$):** o painel está abaixo do ângulo de referência e continua descendo, afastando-se do alvo. Aplica-se atuação forte (`MA` ou `A`) para reverter a queda e elevar a estrutura.
- **Erro negativo e variação positiva ($\varepsilon < 0$, $\Delta\varepsilon > 0$):** o painel ainda está abaixo da referência, mas já se movimenta para cima em direção ao alvo. A atuação é reduzida gradualmente (`A` para `M`) para amortecer a aproximação e evitar sobressinal.
- **Erro positivo e variação negativa ($\varepsilon > 0$, $\Delta\varepsilon < 0$):** o painel encontra-se acima do alvo, porém já está descendo em direção ao *set point*. Mantém-se atuação moderada (`M` ou `B`) para frear a descida e impedir que o ângulo ultrapasse a referência para baixo.
- **Erro positivo e variação positiva ($\varepsilon > 0$, $\Delta\varepsilon > 0$):** o painel está acima da referência e continua subindo. Reduz-se fortemente o comando (`B` ou `MB`) para conter o avanço e trazer a placa de volta ao ângulo desejado.

## 4.7 Inferência e Defuzzificação


Após a inferência pelo método de Mamdani e a agregação das regras ativas, o conjunto fuzzy resultante $\mu_{\mathrm{agg}}(u)$ é convertido em um valor numérico único pelo método do centroide:

$$
u^* = \frac{\sum_{i=1}^{N} u_i \cdot \mu_{\mathrm{agg}}(u_i)}{\sum_{i=1}^{N} \mu_{\mathrm{agg}}(u_i)}
$$

## 4.8 Modelagem e Implementação da Planta

A planta é uma simulação discreta executada no próprio código do controlador (`sketch.ino`, no simulador Wokwi), sem uso da biblioteca `skfuzzy`. A explicação física de cada termo está na seção 4.11.


A dinâmica da estrutura é aproximada por um modelo discreto de primeira ordem (conforme o material de apoio de calibração da planta fornecido na disciplina):

$$
\theta[k] = a \cdot \theta[k-1] + b \cdot u[k] - d_{\mathrm{vento}}[k]
$$

O coeficiente de retenção foi fixado em $a = 0,9$ (valor inicial recomendado pelo material de apoio de calibração), representando uma resposta moderada em que o painel conserva 90% do estado anterior a cada passo de amostragem.

O ganho do atuador ($b$) foi determinado pela condição de regime permanente no *set point* médio ($SP_{\mathrm{med}} = 90^\circ$), assumindo o atuador operando no centro da faixa ($u_{\mathrm{med}} = 50\%$) sob uma perturbação nominal constante de $d = 1^\circ$ por passo. Com $\theta[k] = \theta[k-1] = SP_{\mathrm{med}}$:

$$
SP_{\mathrm{med}} = a \cdot SP_{\mathrm{med}} + b \cdot u_{\mathrm{med}} - d
$$

$$
b = \frac{(1 - a) \cdot SP_{\mathrm{med}} + d}{u_{\mathrm{med}}}
$$

Substituindo os parâmetros adotados:

$$
b = \frac{(1 - 0,9) \cdot 90 + 1}{50} = 0,2
$$

A equação discretizada da planta simulada resulta em:

$$
\theta[k] = 0,9 \cdot \theta[k-1] + 0,2 \cdot u[k] - d
$$

### Verificação do Atuador nos Pontos de Operação

Isolando o sinal de controle $u$ na equação de regime permanente, obtém-se o percentual de atuação necessário para manter cada *set point* em equilíbrio:

$$
u = \frac{(1 - a) \cdot SP + d}{b} = \frac{0,1 \cdot SP + d}{0,2}
$$

Avaliando os três pontos de operação sob a perturbação nominal ($d = 1^\circ$) e na condição sem vento ($d = 0^\circ$):

- **$SP_1 = 30^\circ$:** $u = 20\%$ com perturbação ($15\%$ sem vento), mantendo margem para redução.
- **$SP_2 = 90^\circ$:** $u = 50\%$ com perturbação ($45\%$ sem vento), operando no centro da faixa.
- **$SP_3 = 150^\circ$:** $u = 80\%$ com perturbação ($75\%$ sem vento), preservando folga antes da saturação para compensar rajadas adicionais.

### 4.8.1 Implementação no ESP32 e Integração MQTT

O código do simulador ([sketch.ino](sketch.ino)) está organizado nas seis etapas de controle exigidas, cada uma em funções próprias, e se conecta ao broker MQTT público `broker.hivemq.com` (porta `1883`) pela rede virtual `Wokwi-GUEST`, usando a biblioteca `PubSubClient` declarada em [libraries.txt](libraries.txt).

| Etapa | Funções em `sketch.ino` |
| :--- | :--- |
| Leitura | `readInputs()`, `readHardwareInputs()` |
| Fuzzificação | `fuzzifyInputs()`, `fuzzifyError()`, `fuzzifyDeltaError()` |
| Inferência | `inferFuzzyRules()` |
| Defuzzificação | `defuzzifyCentroid()` |
| Atuação | `applyActuation()`, `stepPlant()` |
| Publicação | `publishTelemetry()` |

#### Tópicos MQTT

| Direção | Tópico | Payload | Função |
| :--- | :--- | :--- | :--- |
| ESP32 $\rightarrow$ Broker | `c213/fuzzy_solar_c13/telemetry` | JSON (`k`, `sp`, `pv`, `err`, `derr`, `u`, `d`, `auto`) | Telemetria publicada a cada passo (`200 ms`) |
| Broker $\rightarrow$ ESP32 | `c213/fuzzy_solar_c13/cmd/sp` | `"30"`, `"90"`, `"150"` (ou `0..180`) | Altera o *set point* remotamente |
| Broker $\rightarrow$ ESP32 | `c213/fuzzy_solar_c13/cmd/disturbance` | Valor numérico em °/passo (ex.: `"0"`, `"1"`) | Ajusta a perturbação de vento ($d$) |
| Broker $\rightarrow$ ESP32 | `c213/fuzzy_solar_c13/cmd/auto` | `"1"`, `"0"` ou `"toggle"` | Liga/desliga o ciclo automático `30° → 90° → 150°` |
| Broker $\rightarrow$ ESP32 | `c213/fuzzy_solar_c13/cmd/reset` | `"1"` | Reinicia a simulação ($\theta = 0^\circ$) |

## 4.9 Dashboard Interativo

O dashboard é um arquivo único ([dashboard/index.html](dashboard/index.html)), sem servidor próprio. Ele se conecta ao broker `broker.hivemq.com` via MQTT sobre WebSocket seguro (`wss://…:8884/mqtt`, biblioteca mqtt.js) e assina `c213/fuzzy_solar_c13/telemetry`, a mesma telemetria que o ESP32/Wokwi publica a cada 200 ms.

**Entradas (comandos publicados nos tópicos `cmd/…`):**
- botões SP1 = 30°, SP2 = 90° e SP3 = 150°, mais um controle deslizante de set point livre (0–180°);
- controle deslizante da perturbação *d* (0 a 5 °/passo);
- liga/desliga do ciclo automático e reinício da simulação (θ = 0°).

**Visualizações em tempo real:**
- valores atuais de θ (variável controlada), SP, erro, Δerro, saída *u*, perturbação *d* e passo/tempo;
- gráficos de resposta temporal de θ × SP, do erro e da saída *u*, com janela de 300 passos (60 s);
- animação do painel solar (sol = referência, painel = posição real);
- fuzzificação ao vivo, com o grau de pertinência de erro e Δerro em cada termo, e a matriz de regras com a força de disparo de cada regra;
- métricas calculadas ao vivo para cada degrau de SP (tempo de acomodação ±2°, sobressinal, erro de regime) e histórico por SP;
- exportação CSV, pausa dos gráficos e tema claro/escuro.

**Modo "Simulação local":** roda no próprio navegador o mesmo controlador do `sketch.ino` (mesmas funções de pertinência, regras, centroide e planta). Serve para testar o dashboard sem o Wokwi e coincide numericamente com a simulação em Python (θ = 143,21° em regime para SP = 150°).

## 4.10 Resultados e Análise

Condições: θ(0) = 0°, *d* = 1 °/passo, Ts = 0,2 s, 200 passos (40 s) por set point. Os resultados vêm de [analise/simulacao.py](analise/simulacao.py), que replica o `sketch.ino` sem usar `skfuzzy`. As figuras estão em [analise/](analise/).

| | SP1 = 30° | SP2 = 90° | SP3 = 150° |
|---|---|---|---|
| Valor final de θ | 36,79° | 90,00° | 143,21° |
| **Erro em regime** | **+6,79°** | **0,00°** | **−6,79°** |
| Sobressinal | 6,79° (22,6 %) | 0,24° (0,27 %) | 0 (não alcança o SP) |
| Tempo de acomodação (±2° do SP) | não acomoda | 2,0 s | não acomoda |
| Tempo de acomodação (2 % do valor final) | 1,2 s | 2,0 s | 5,0 s |
| Atuação em regime *u* | 23,4 % | 50,0 % | 76,6 % |

Gráficos: `fig_resposta_sps.png` (resposta com a banda de ±2°), `fig_comparacao_u.png` (comparação normalizada e sinal *u*), `fig_ciclo_auto.png` (ciclo 30→90→150→30) e `fig_perturbacao.png` (degrau de vento em SP = 90°).

![Resposta temporal nos três set points](analise/fig_resposta_sps.png)

![Comparação normalizada e sinal de controle u](analise/fig_comparacao_u.png)

![Ciclo automático 30° → 90° → 150° → 30°](analise/fig_ciclo_auto.png)

![Rejeição de perturbação em SP = 90°](analise/fig_perturbacao.png)

### Comentários

**SP2 = 90° (ponto de projeto).** É o melhor caso: erro de regime nulo e sobressinal desprezível (0,24°). O ganho *b* foi calculado justamente para que *u* = 50 % mantenha 90° com *d* = 1 (ver 4.11). Nesse ponto a regra central (erro ZE, Δerro ZE → `M` = 50 %) coincide com a atuação que a planta exige. Acomoda em 2,0 s.

**SP1 = 30° e SP3 = 150°.** A resposta é estável, sem oscilação sustentada, mas **estaciona fora da tolerância de ±2° definida no projeto**. Isso é erro de regime permanente simétrico de 6,79°, e a causa é o controlador:

- O controlador é Fuzzy-PD e não tem ação integral. Em regime (Δerro = 0), o *u* depende só do erro.
- A planta exige *u* = 20 % em 30° e 80 % em 150° (*u* = (0,1·SP + *d*)/0,2).
- Com erro nulo, a base de regras devolve 50 %, que só serve para 90°. Para obter 20 % ou 80 %, o controlador precisa de um erro não nulo, que é o que se observa.
- O ponto de equilíbrio confere com a conta: em 30°, 0,1·36,79 = 0,2·23,4 − 1 = 3,68.

Em 30° o erro é positivo e aparece como sobressinal (θ passa do SP, sobe até 36,79° e para). Em 150° o erro é negativo (θ para em 143,21°, sem alcançar o SP). Ou seja, o "sobressinal" de 22,6 % em SP1 é, na prática, o erro de regime, e não uma oscilação.

**Tempo de acomodação.** Pelo critério de ±2° em torno do SP, só o SP2 acomoda (2,0 s). Pelo critério de 2 % do valor final, que mede a velocidade da resposta, os tempos são 1,2 s, 2,0 s e 5,0 s. O SP3 é o mais lento porque o atuador é solicitado a 76,6 % e a planta tem inércia (*a* = 0,9). O SP1 é o mais rápido porque a distância percorrida é menor.

**Rejeição de perturbação (`fig_perturbacao.png`).** Com SP = 90° estabilizado e *d* indo de 0 para 3 °/passo, o θ cai e estabiliza com erro de aproximadamente −1,7°. O controlador reage, mas não elimina o desvio, pelo mesmo motivo (ausência de integral).

**Conclusão e melhoria.** O controlador cumpre o papel de seguir o SP com resposta rápida, estável e sem oscilação, mas o erro de regime nos extremos é um limite real do Fuzzy-PD em uma planta com perturbação constante. Duas saídas possíveis: (i) acrescentar a integral do erro (Fuzzy-PID, como indica o material de apoio de calibração); (ii) aumentar o ganho em torno de erro nulo, com cuidado, já que, como visto na seção 4.5, *b*·Kp > 1,9 gera ciclo limite.

**Sobre a tolerância de ±2° e a mudança para ±5°.** A tolerância de ±2° foi adotada apenas como meta inicial de projeto (seção de universos de discurso), mas não pôde ser mantida na prática dentro do controlador: quando aplicada diretamente como largura do conjunto `ZE`, elevou o ganho local e causou ciclo limite, tendo de ser alterada para −5° a +5° para garantir estabilidade. Além disso, **esse valor de ±2° não é fixo nem obrigatório para a documentação apresentada**: a referência de Duffie & Beckman (2013) modela a perda pelo cosseno do ângulo e não fixa um limite rígido. Por essa mesma relação, a sintonia adotada de ±5° representa perda óptica inferior a 0,4% ($\cos(5^\circ) \approx 0{,}9962$), e mesmo o erro de regime de 6,79° nos extremos (SP1 e SP3) resulta em perda óptica de cerca de 0,7% ($\cos(6{,}79^\circ) \approx 0{,}993$), contra 0,06% para 2°. Reduzir a largura do `ZE` de volta para ±2° não é uma solução segura por causa da instabilidade já verificada; para reduzir o erro de regime nos extremos sem perder estabilidade, a correção adequada é adicionar ação integral (Fuzzy-PID).

## 4.11 Explicação da Planta

A planta simula um rastreador solar de eixo único: um painel fotovoltaico de 0° a 180° (leste–oeste) movido por um atuador elétrico linear com redução, comandado por PWM (*u*, de 0 a 100 %). O modelo discretizado, com Ts = 0,2 s, é:

**θ[k] = 0,9 · θ[k−1] + 0,2 · u[k] − d**

| Termo | Significado físico |
|---|---|
| **θ[k]** | Ângulo do painel no instante atual (°), medido pelo inclinômetro. Saturado entre 0° e 180° (fins de curso mecânicos). |
| **0,9 · θ[k−1] (a = 0,9)** | Inércia/memória. A cada passo o painel "conserva" 90 % do estado anterior, resultado da massa da estrutura e da redução do atuador. Ele não salta para a posição comandada, e a constante de tempo é de cerca de 1/(1−a) = 10 passos (2 s). O que não é conservado (10 %) volta a depender de *u* e de *d*. |
| **0,2 · u[k] (b = 0,2)** | Efeito do atuador: cada 1 % de PWM adiciona 0,2° por passo. Com *u* = 100 % o avanço máximo é +20°/passo, o que define o universo de Δerro em [−20°, +20°]. É o ganho do motor/redução. |
| **− d** | Perturbação: rajadas de vento e atrito no eixo que empurram o painel contra o movimento. Nominal 1 °/passo e ajustável no dashboard. |

**Regime permanente.** Impondo θ[k] = θ[k−1] = θ∞: θ∞ = (b·u − d)/(1 − a) = 2·u − 10·d. O ganho estático é b/(1−a) = 2 °/%, ou seja, 100 % de PWM levaria a 190° (satura em 180°) e *u* = 0 % empurraria para 0° (θ cai até o fim de curso). Assim, todos os SPs ficam dentro da capacidade do atuador.

**Calibração de *b*.** Seguindo o método do setpoint médio do material de apoio, escolhe-se *a* = 0,9 pela inércia desejada e calcula-se *b* para que, em SP_méd = 90° com *u*_méd = 50 % e *d* = 1, valha o equilíbrio:

b = ((1 − a)·SP_méd + d)/u_méd = (0,1·90 + 1)/50 = 0,2

(O termo +*d* aparece porque, aqui, a perturbação é subtraída e precisa ser compensada pelo atuador.)

**Atuação necessária em cada ponto:** *u* = (0,1·SP + *d*)/0,2 = 20 % (30°), 50 % (90°) e 80 % (150°), com margem antes da saturação. Sem vento, ficam em 15 %, 45 % e 75 %.

**Por que a perturbação importa para o controlador?** Como −*d* é constante, o atuador precisa de *u* ≠ 0 só para vencer o vento. Esse é o motivo do erro de regime em SP1 e SP3 explicado em 4.10: o controlador fuzzy PD sem integral não "aprende" o *u* de regime que cada SP exige.

## Declaração de Uso de Inteligência Artificial

Ferramentas de inteligência artificial foram utilizadas como apoio pontual na elaboração deste trabalho, restringindo-se às seguintes finalidades:

1. **Busca de referências bibliográficas técnicas:** etapa utilizada para fundamentar fisicamente a escolha das tolerâncias do controlador e evitar a definição arbitrária desses valores.
2. **Transcrição e formatação matemática:** conversão de equações previamente deduzidas pelo grupo para a sintaxe LaTeX em Markdown, visando melhorar a clareza visual e a organização da documentação.
3. **Documentação e organização do código-fonte:** apoio na adição de comentários concisos, na separação do código em funções claras conforme a estrutura do trabalho e na integração da comunicação MQTT no simulador.
4. **Dashboard interativo (seção 4.9):** apoio na geração do código HTML/JavaScript do dashboard (`dashboard/index.html`), incluindo a conexão MQTT via WebSocket, os gráficos em tempo real e o modo de simulação local, que reproduz no navegador a lógica do `sketch.ino`. O grupo revisou e testou a interface.

Todo o código, parâmetros da planta, regras fuzzy e decisões de projeto foram revisados, validados e dominados pelos integrantes do grupo.

## Referências

- Duffie, J. A., & Beckman, W. A. (2013). *Solar Engineering of Thermal Processes* (4th ed.). Wiley.
- Fisher, C. J. (2010). *Using an Accelerometer for Inclination Sensing* (Application Note AN-1057). Analog Devices.
