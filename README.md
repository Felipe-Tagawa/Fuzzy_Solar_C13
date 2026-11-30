# Controle Fuzzy-PD para Orientação de Painel Solar

Projeto de um sistema de controle em malha fechada utilizando lógica Fuzzy-PD para o posicionamento angular de um painel fotovoltaico de eixo único.

## Descrição da Aplicação

Um rastreador solar de eixo único ajusta a inclinação de um módulo fotovoltaico ao longo do dia para acompanhar o movimento aparente do Sol no sentido Leste–Oeste (0° a 180°). Em instalações fixas, a incidência perpendicular ocorre apenas durante uma fração do dia, o que limita o aproveitamento energético. O alinhamento contínuo com o ângulo de referência busca maximizar a captação de irradiância direta.

O posicionamento da estrutura configura um problema clássico de controle em malha fechada. Devido à massa do painel e à redução do atuador linear, o conjunto apresenta inércia mecânica e não responde instantaneamente ao comando: acionamentos excessivos tendem a gerar sobressinal e oscilações, enquanto esforços baixos tornam a acomodação lenta. Como o equipamento opera exposto ao tempo, perturbações como rajadas de vento e variações de atrito desviariam a posição em malha aberta. A lógica fuzzy foi escolhida por lidar bem com não linearidades difíceis de modelar com exatidão, traduzindo o comportamento desejado em regras linguísticas.

## Definição do Sistema

| Elemento | Descrição | Faixa de Operação |
| :--- | :--- | :--- |
| Variável controlada (θ) | Ângulo de inclinação do painel solar | $0^\circ$ a $180^\circ$ |
| Variável manipulada (u) | Sinal de acionamento do atuador (PWM) | $0\%$ a $100\%$ |
| Referência (SP) | Ângulos alvo (manhã, meio-dia e tarde) | $30^\circ$, $90^\circ$ e $150^\circ$ |
| Sensor | Inclinômetro no eixo de rotação | $0^\circ$ a $180^\circ$ |
| Atuador | Atuador elétrico linear | $0\%$ a $100\%$ |
| Perturbação (d) | Rajadas de vento, clima e atrito no eixo | $1^\circ/\mathrm{passo}$ |

## Modelagem e Calibração da Planta

A dinâmica da estrutura é aproximada por um modelo discreto de primeira ordem (escolhido com base no arquivo disponibilizado e mostrado em aula):

$$
\theta[k] = a \cdot \theta[k-1] + b \cdot u[k] - d_{\mathrm{vento}}[k]
$$

O coeficiente de retenção foi fixado em $a = 0,9$ (escolhido com base no material do Samuel), representando uma resposta moderada em que o painel conserva 90% do estado anterior a cada passo de amostragem.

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

## Projeto do Controlador Fuzzy-PD

O controlador utiliza duas entradas — erro ($\varepsilon$) e variação do erro ($\Delta\varepsilon$) — e gera o sinal de atuação ($u$) de 0% a 100%.

- **Erro:** $\varepsilon = PV - SP = \theta_{\mathrm{atual}} - \theta_{\mathrm{ref}}$
- **Variação do erro:** $\Delta\varepsilon = \varepsilon_{\mathrm{atual}} - \varepsilon_{\mathrm{anterior}}$ (para um *set point* fixo, equivale a $\theta[k] - \theta[k-1]$)

### Universo de Discurso e Tolerância do Erro

Os limites teóricos do erro são obtidos por $\varepsilon_{\max} = PV_{\max} - SP_{\min}$ e $\varepsilon_{\min} = PV_{\min} - SP_{\max}$. Considerando a faixa completa de operação do painel (0° a 180°), o universo de discurso do erro foi definido em $[-180^\circ, +180^\circ]$.

A tolerância angular foi estabelecida em $\varepsilon_{\mathrm{tol}} = \pm 2^\circ$. Pela relação do cosseno aplicada à irradiância direta em módulos fotovoltaicos planos (Duffie & Beckman, 2013), um desalinhamento de 2° produz perda óptica inferior a 0,07% ($\cos(2^\circ) \approx 0,9994$), preservando a eficiência de geração sem submeter o atuador a acionamentos constantes por desvios desprezíveis.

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

### Base de Regras

A base de regras relaciona o erro ($\varepsilon$) e a variação do erro ($\Delta\varepsilon$) para determinar o nível de atuação ($u$), empregando o operador mínimo (lógica E) na combinação dos antecedentes e o operador máximo (lógica OU) na agregação das regras ativadas - assim como mostrado pelo monitor.

| $\varepsilon \setminus \Delta\varepsilon$ | MN | PN | ZE | PP | MP |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **MN** | MA | MA | MA | A | M |
| **PN** | MA | MA | A | M | B |
| **ZE** | MA | A | M | B | MB |
| **PP** | A | M | B | MB | MB |
| **MP** | M | B | MB | MB | MB |

A construção da matriz baseou-se na simetria diagonal implementada em sala.

- **Erro negativo e variação negativa ($\varepsilon < 0$, $\Delta\varepsilon < 0$):** o painel está abaixo do ângulo de referência e continua descendo, afastando-se do alvo. Aplica-se atuação forte (`MA` ou `A`) para reverter a queda e elevar a estrutura.
- **Erro negativo e variação positiva ($\varepsilon < 0$, $\Delta\varepsilon > 0$):** o painel ainda está abaixo da referência, mas já se movimenta para cima em direção ao alvo. A atuação é reduzida gradualmente (`A` para `M`) para amortecer a aproximação e evitar sobressinal.
- **Erro positivo e variação negativa ($\varepsilon > 0$, $\Delta\varepsilon < 0$):** o painel encontra-se acima do alvo, porém já está descendo em direção ao *set point*. Mantém-se atuação moderada (`M` ou `B`) para frear a descida e impedir que o ângulo ultrapasse a referência para baixo.
- **Erro positivo e variação positiva ($\varepsilon > 0$, $\Delta\varepsilon > 0$):** o painel está acima da referência e continua subindo. Reduz-se fortemente o comando (`B` ou `MB`) para conter o avanço e trazer a placa de volta ao ângulo desejado.

### Inferência e Defuzzificação

Após a inferência pelo método de Mamdani e a agregação das regras ativas, o conjunto fuzzy resultante $\mu_{\mathrm{agg}}(u)$ é convertido em um valor numérico único pelo método do centroide:

$$
u^* = \frac{\sum_{i=1}^{N} u_i \cdot \mu_{\mathrm{agg}}(u_i)}{\sum_{i=1}^{N} \mu_{\mathrm{agg}}(u_i)}
$$

## Integração MQTT

O código do simulador ([sketch.ino](sketch.ino)) está estruturado nas seis etapas de controle — **leitura**, **fuzzificação**, **inferência**, **defuzzificação**, **atuação** e **publicação** — e se conecta ao broker MQTT público `broker.hivemq.com` (porta `1883`) utilizando a rede virtual `Wokwi-GUEST` e a biblioteca `PubSubClient` declarada em [libraries.txt](libraries.txt).

### Tópicos MQTT

| Direção | Tópico | Payload | Função |
| :--- | :--- | :--- | :--- |
| ESP32 $\rightarrow$ Broker | `c213/fuzzy_solar_c13/telemetry` | JSON (`k`, `sp`, `pv`, `err`, `derr`, `u`, `d`, `auto`) | Telemetria publicada a cada passo (`200 ms`) |
| Broker $\rightarrow$ ESP32 | `c213/fuzzy_solar_c13/cmd/sp` | `"30"`, `"90"`, `"150"` (ou `0..180`) | Altera o *set point* remotamente |
| Broker $\rightarrow$ ESP32 | `c213/fuzzy_solar_c13/cmd/disturbance` | Valor numérico em °/passo (ex.: `"0"`, `"1"`) | Ajusta a perturbação de vento ($d$) |
| Broker $\rightarrow$ ESP32 | `c213/fuzzy_solar_c13/cmd/auto` | `"1"`, `"0"` ou `"toggle"` | Liga/desliga o ciclo automático `30° → 90° → 150°` |
| Broker $\rightarrow$ ESP32 | `c213/fuzzy_solar_c13/cmd/reset` | `"1"` | Reinicia a simulação ($\theta = 0^\circ$) |

## Declaração de Uso de Inteligência Artificial

Ferramentas de inteligência artificial foram utilizadas como apoio pontual na elaboração deste trabalho, restringindo-se às seguintes finalidades:

1. **Busca de referências bibliográficas técnicas:** etapa utilizada para fundamentar fisicamente a escolha das tolerâncias do controlador e evitar a definição arbitrária desses valores.
2. **Transcrição e formatação matemática:** conversão de equações previamente deduzidas pelo grupo para a sintaxe LaTeX em Markdown, visando melhorar a clareza visual e a organização da documentação.
3. **Documentação e organização do código-fonte:** apoio na adição de comentários concisos, na separação do código em funções claras conforme a estrutura do trabalho e na integração da comunicação MQTT no simulador.

Todo o código, parâmetros da planta, regras fuzzy e decisões de projeto foram revisados, validados e dominados pelos integrantes do grupo.

## Referências

- Duffie, J. A., & Beckman, W. A. (2013). *Solar Engineering of Thermal Processes* (4th ed.). Wiley.
- Fisher, C. J. (2010). *Using an Accelerometer for Inclination Sensing* (Application Note AN-1057). Analog Devices.
