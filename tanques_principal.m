%% PROJETO TANQUES ACOPLADOS (TK-101 / TK-102) - SCRIPT PRINCIPAL
% Projeto Interdisciplinar de Controle e Automacao 2 - UFRPE / UABJ
% -------------------------------------------------------------------------
% COMO USAR
%   Cada etapa e UMA secao deste arquivo. Clique dentro da secao e aperte
%   Ctrl+Enter (ou "Run Section") para roda-la, na ordem 0, 1, 2, 3, 4, 5.
%   F5 roda tudo de uma vez.
%
% ARQUIVOS DA PASTA (so isto)
%   tanques_principal.m     -> este arquivo (etapas + funcoes no final)
%   parametros_planta.m     -> numeros da bancada (mude SO la)
%   tanques_simu.slx        -> Simulink: diagrama AZUL = planta fenomenologica
%                              e diagrama LARANJA = planta identificada (MQ).
%   construir_modelo_simulink.m -> gera o tanques_simu.slx (rode uma vez,
%                              antes deste arquivo, digitando
%                              construir_modelo_simulink no Command Window)
%   dados_tk101_vtscada.csv, tk-102_teste2.txt -> ensaios da bancada
%
% Os resultados de cada etapa ficam no workspace (structs E1 ... E5), entao
% uma etapa usa o que a anterior calculou sem salvar arquivos.
% -------------------------------------------------------------------------

%% 0. PREPARACAO (rode sempre primeiro)
clear; clc; close all;
pasta = fileparts(mfilename('fullpath'));
if ~isempty(pasta), cd(pasta); end          % trabalha na pasta do projeto
P = parametros_planta();
if ~isfile([P.modelo '.slx'])
    error(['Simulink "%s.slx" nao encontrado nesta pasta. Gere antes com:\n' ...
           '   construir_modelo_simulink'], P.modelo);
end
cor_fen = [0.00 0.35 0.80];                 % azul    = modelo fenomenologico
cor_mq  = [0.90 0.50 0.00];                 % laranja = modelo MQ (real)
fprintf('Preparacao concluida. Rode agora a Etapa 1.\n');


%% ETAPA 1 - MODELAGEM FENOMENOLOGICA E FUNCOES DE TRANSFERENCIA
% -------------------------------------------------------------------------
%  1) Simula o modelo nao linear (diagrama AZUL do Simulink) em malha aberta
%     e confere o regime permanente com o calculo analitico;
%  2) Calcula o ponto de operacao e lineariza por Taylor -> G(s) 2x2;
%  3) Analisa o acoplamento pela RGA e define o pareamento das malhas;
%  4) Valida G(s) contra o modelo nao linear (degraus pequenos no Simulink);
%  Resultados em E1.
%
%  Equacoes:  A1 dh1/dt = Q1(u1) - q12(h1)
%             A2 dh2/dt = q12(h1) - Q2(u2)
%             Qi = Kb_pwm_i*max(ui - u_zm_i, 0)
%             q12 = C12*sqrt(h1 - h_zm1 + h_queda)   (h1 > h_zm1)
% -------------------------------------------------------------------------
exigir_etapas({}, who);
close all;

% ---- CONFIGURACAO DOS ENSAIOS (mude aqui)
% Ensaio em malha aberta a partir dos tanques vazios: [tempo, PWM]
ens.Tsim  = [];                    % [] = automatico (5 constantes de tempo)
ens.uman1 = [0, 0;  10, 40];       % degrau em M-101
ens.uman2 = [0, 0; 120, 65];       % degrau em M-102
% Degraus pequenos para validar a linearizacao (em torno de h10, h20)
du1 = 5.0;   TsimA = 220;          % ensaio A: +du1 em M-101
du2 = 5.0;   TsimB = 120;          % ensaio B: +du2 em M-102
t_deg = 10;
% Frequencias para a RGA [rad/s]
w_rga = [0.002, 0.01, 0.05];

% Conferencia analitica do regime permanente (vale para qualquer degrau)
u1_fin  = min(ens.uman1(end, 2), 100);
u2_fin  = min(ens.uman2(end, 2), 100);
q12_min = P.C12 * sqrt(P.h_queda);              % q12 assim que h1 passa de h_zm1
u1_min  = P.u_zm1 + q12_min / P.Kb_pwm1;        % PWM minimo p/ TK-101 acumular
Q1_fin  = P.Kb_pwm1 * max(u1_fin - P.u_zm1, 0);
if Q1_fin > q12_min
    h1_eq = min((Q1_fin / P.C12)^2 - P.h_queda + P.h_zm1, P.hmax);
else
    h1_eq = P.h_zm1;                            % TK-101 nao acumula nivel
end
q12_eq = (h1_eq > P.h_zm1) * P.C12 * sqrt(max(h1_eq - P.h_zm1 + P.h_queda, 0));
Q2_fin = P.Kb_pwm2 * max(u2_fin - P.u_zm2, 0);
dh2_eq = (q12_eq - Q2_fin) / P.A2;              % inclinacao final de h2 [cm/s]
u2_bal = P.u_zm2 + q12_eq / P.Kb_pwm2;          % PWM que equilibraria TK-102

% Tempo de simulacao: ultimo degrau + 5 constantes de tempo no equilibrio
if h1_eq > P.h_zm1
    tau_eq = P.A1 / (P.C12 / (2 * sqrt(h1_eq - P.h_zm1 + P.h_queda)));
else
    tau_eq = 0;
end
if isempty(ens.Tsim)
    ens.Tsim = max([ens.uman1(:,1); ens.uman2(:,1)]) + 5 * tau_eq;
end

% ---- 1. MALHA ABERTA NAO LINEAR (SIMULINK - DIAGRAMA AZUL)
cen0 = struct('Tsim', ens.Tsim, 'h1_0', 0, 'h2_0', 0, 'modo1', 0, 'modo2', 0, ...
              'uman1', ens.uman1, 'uman2', ens.uman2);
R0 = simular_malha(P, cen0);

fprintf('=== 1. MALHA ABERTA: SIMULINK x CALCULO ANALITICO ===\n');
fprintf('q12 minimo (h1 = h_zm1)          : %7.2f cm^3/s\n', q12_min);
fprintf('PWM minimo de M-101 p/ acumular  : %7.1f %%\n', u1_min);
fprintf('h1 de equilibrio (u1 = %5.1f %%)  : analitico = %6.2f cm | Simulink = %6.2f cm (Tsim = %.0f s)\n', ...
    u1_fin, h1_eq, R0.fen.h1(end), ens.Tsim);
fprintf('Inclinacao de h2 (u2 = %5.1f %%)  : %+8.4f cm/s\n', u2_fin, dh2_eq);
fprintf('PWM de M-102 que equilibra TK-102: %7.1f %%\n\n', u2_bal);

% ---- 2. PONTO DE OPERACAO E LINEARIZACAO -> G(s)
L = linearizar_planta(P, P.h10, P.h20);

fprintf('=== 2. PONTO DE OPERACAO (h10 = %.1f cm, h20 = %.1f cm) ===\n', L.h10, L.h20);
fprintf('q12_0 = %.3f cm^3/s | u10 = %.2f %% | u20 = %.2f %%\n\n', L.q12_0, L.u10, L.u20);
fprintf('=== MATRIZ DE FUNCOES DE TRANSFERENCIA G(s) ===\n');
fprintf('G11(s) = %.4f / (%.2f s + 1)        [1a ordem, autorregulatorio]\n', L.K1, L.tau1);
fprintf('G12(s) = 0                            [M-102 nao afeta TK-101]\n');
fprintf('G21(s) = %.5f / (s (%.2f s + 1))   [acoplamento via q12]\n', L.K21, L.tau1);
fprintf('G22(s) = -%.5f / s                  [integrador, ganho negativo]\n\n', L.Ki2);

% ---- 3. ACOPLAMENTO E PAREAMENTO (RGA DE BRISTOL)
%  A RGA nao identifica nem sintoniza: so indica qual entrada controla qual saida.
fprintf('=== 3. MATRIZ DE GANHO RELATIVO (RGA) ===\n');
lambda11 = zeros(size(w_rga));
for i = 1:numel(w_rga)
    Gw  = squeeze(freqresp(L.G, w_rga(i)));
    RGA = Gw .* inv(Gw).';
    lambda11(i) = real(RGA(1, 1));
    fprintf('w = %.3f rad/s -> Lambda = [%.3f %.3f; %.3f %.3f]\n', w_rga(i), ...
        real(RGA(1,1)), real(RGA(1,2)), real(RGA(2,1)), real(RGA(2,2)));
end
fprintf('Pareamento: u1 (M-101) -> h1 (TK-101) e u2 (M-102) -> h2 (TK-102)\n\n');

% ---- 4. VALIDACAO DE G(s) CONTRA O MODELO NAO LINEAR
cenA = struct('Tsim', TsimA, 'h1_0', L.h10, 'h2_0', L.h20, 'modo1', 0, 'modo2', 0, ...
              'uman1', [0, L.u10; t_deg, L.u10 + du1], 'uman2', [0, L.u20]);
cenB = struct('Tsim', TsimB, 'h1_0', L.h10, 'h2_0', L.h20, 'modo1', 0, 'modo2', 0, ...
              'uman1', [0, L.u10], 'uman2', [0, L.u20; t_deg, L.u20 + du2]);
RA = simular_malha(P, cenA);
RB = simular_malha(P, cenB);

dh1_nl_A  = RA.fen.h1 - L.h10;   dh2_nl_A = RA.fen.h2 - L.h20;
dh1_nl_B  = RB.fen.h1 - L.h10;   dh2_nl_B = RB.fen.h2 - L.h20;
dh1_lin_A = lsim(L.G11, RA.fen.u1 - L.u10, RA.t);
dh2_lin_A = lsim(L.G21, RA.fen.u1 - L.u10, RA.t);
dh2_lin_B = lsim(L.G22, RB.fen.u2 - L.u20, RB.t);

m_G11 = metricas_ajuste(dh1_nl_A, dh1_lin_A);
m_G21 = metricas_ajuste(dh2_nl_A, dh2_lin_A);
m_G22 = metricas_ajuste(dh2_nl_B, dh2_lin_B);
desvio_G12 = max(abs(dh1_nl_B));

fprintf('=== 4. LINEARIZACAO x NAO LINEAR (degraus de +%.0f %% PWM) ===\n', du1);
fprintf('G11(s): FIT = %6.2f %% | RMSE = %.4f cm\n', m_G11.fit, m_G11.rmse);
fprintf('G21(s): FIT = %6.2f %% | RMSE = %.4f cm\n', m_G21.fit, m_G21.rmse);
fprintf('G22(s): FIT = %6.2f %% | RMSE = %.4f cm\n', m_G22.fit, m_G22.rmse);
fprintf('G12(s): maior variacao de h1 com degrau em M-102 = %.2e cm\n\n', desvio_G12);

% ---- 5. GRAFICOS
figure('Color', 'w', 'Name', 'Etapa 1 - Malha aberta nao linear');
subplot(2,1,1);
plot(R0.t, R0.fen.h1, '-', 'Color', cor_fen, 'LineWidth', 1.7); hold on;
plot(R0.t, R0.fen.h2, '--', 'Color', [0.80 0.10 0.10], 'LineWidth', 1.7);
yline(h1_eq, ':', sprintf('h_{1,eq} analitico = %.2f cm', h1_eq), ...
    'Color', cor_fen, 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
grid on; box on; ylim([0, P.hmax + 1]);
xlabel('Tempo [s]'); ylabel('Nivel [cm]');
title('Modelo fenomenologico nao linear - malha aberta');
legend('TK-101 (h_1)', 'TK-102 (h_2)', 'Location', 'best');
subplot(2,1,2);
stairs(R0.t, R0.fen.u1, '-', 'Color', cor_fen, 'LineWidth', 1.5); hold on;
stairs(R0.t, R0.fen.u2, '--', 'Color', [0.80 0.10 0.10], 'LineWidth', 1.5);
yline(u1_min, ':', sprintf('PWM minimo M-101 = %.1f %%', u1_min), ...
    'Color', cor_fen, 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
grid on; box on; ylim([-5, 105]);
xlabel('Tempo [s]'); ylabel('PWM [%]');
title('Entradas aplicadas as bombas');
legend('M-101 (u_1)', 'M-102 (u_2)', 'Location', 'best');

figure('Color', 'w', 'Name', 'Etapa 1 - Validacao da linearizacao G(s)');
subplot(2,2,1);
plot(RA.t, dh1_nl_A, '-', 'Color', cor_fen, 'LineWidth', 1.7); hold on;
plot(RA.t, dh1_lin_A, 'k--', 'LineWidth', 1.4);
grid on; xlabel('Tempo [s]'); ylabel('\Delta h_1 [cm]');
title(sprintf('G_{11}(s): +%.0f%% em M-101 | FIT = %.1f%%', du1, m_G11.fit));
legend('Nao linear', 'Linear', 'Location', 'southeast');
subplot(2,2,2);
plot(RB.t, dh1_nl_B, '-', 'Color', cor_fen, 'LineWidth', 1.7); hold on;
plot(RB.t, zeros(size(RB.t)), 'k--', 'LineWidth', 1.4);
grid on; ylim([-0.5, 0.5]); xlabel('Tempo [s]'); ylabel('\Delta h_1 [cm]');
title('G_{12}(s) = 0: M-102 nao afeta TK-101');
legend('Nao linear', 'Linear', 'Location', 'best');
subplot(2,2,3);
plot(RA.t, dh2_nl_A, '-', 'Color', [0.80 0.10 0.10], 'LineWidth', 1.7); hold on;
plot(RA.t, dh2_lin_A, 'k--', 'LineWidth', 1.4);
grid on; xlabel('Tempo [s]'); ylabel('\Delta h_2 [cm]');
title(sprintf('G_{21}(s): acoplamento via q_{12} | FIT = %.1f%%', m_G21.fit));
legend('Nao linear', 'Linear', 'Location', 'northwest');
subplot(2,2,4);
plot(RB.t, dh2_nl_B, '-', 'Color', [0.80 0.10 0.10], 'LineWidth', 1.7); hold on;
plot(RB.t, dh2_lin_B, 'k--', 'LineWidth', 1.4);
grid on; xlabel('Tempo [s]'); ylabel('\Delta h_2 [cm]');
title(sprintf('G_{22}(s): +%.0f%% em M-102 | FIT = %.1f%%', du2, m_G22.fit));
legend('Nao linear', 'Linear', 'Location', 'southwest');


E1 = struct('L', L, 'R0', R0, 'h1_eq', h1_eq, 'u1_min', u1_min, 'q12_min', q12_min, ...
            'u2_bal', u2_bal, 'm_G11', m_G11, 'm_G21', m_G21, 'm_G22', m_G22, ...
            'lambda11', lambda11);
fprintf('Etapa 1 concluida (resultados em E1).\n');


%% ETAPA 2 - CONTROLE PID (MODELO TEORICO)
% -------------------------------------------------------------------------
%  Estrutura (slides do Prof. Moises Tavares e CLP Delta):
%    C(s) = Kp*(1 + 1/(Ti s) + Td s) = Kp + Ki/s + Kd s,  Ki = Kp/Ti, Kd = Kp*Td
%    derivada filtrada (Tf = Td/8) aplicada na medicao, anti-windup (clamping),
%    PWM limitado a 0-100 %, periodo do CLP Ts.
%  Malha 1 (M-101 -> TK-101): acao reversa, e1 = SP1 - h1
%  Malha 2 (M-102 -> TK-102): acao direta,  e2 = h2 - SP2 (G22 < 0)
%
%  Sintonias calculadas sobre G(s) da Etapa 1 e testadas no Simulink
%  (diagrama AZUL, planta nao linear). Resultados em E2.
% -------------------------------------------------------------------------
exigir_etapas({'E1'}, who);
close all;
L = E1.L;
cores = {[0.00 0.35 0.80], [0.10 0.60 0.10], [0.85 0.10 0.10]};
estilos = {'-', '--', '-.'};

% ---- CONFIGURACAO (mude aqui)
lambda1_pi  = 25.0;     % Malha 1: IMC-PI  - constante de tempo desejada [s]
lambda1_pid = 25.0;     % Malha 1: IMC-PID - constante de tempo desejada [s]
lambda2     = 15.0;     % Malha 2: constante de tempo desejada (SIMC) [s]
lambda2_rap = 8.0;      % Malha 2: sintonia rapida para comparacao [s]
sigma_ruido = 0.15;     % Ruido de medicao simulado (vibracao das celulas) [cm]

% ---- 1. MODELOS USADOS NA SINTONIA
mdl1 = struct('K', L.K1, 'tau', L.tau1, 'theta', P.theta1_nom);   % FOPDT
mdl2 = struct('Ki', L.Ki2, 'theta', P.theta2_nom);                % integrador
fprintf('=== 1. MODELOS PARA SINTONIA (h10 = %.1f cm) ===\n', L.h10);
fprintf('TK-101: G11 = %.4f/(%.2f s + 1), theta efetivo = %.1f s\n', mdl1.K, mdl1.tau, mdl1.theta);
fprintf('TK-102: G22 = -%.5f/s,              theta efetivo = %.1f s\n\n', mdl2.Ki, mdl2.theta);

% ---- 2. TABELAS DE SINTONIA
lista1 = {sintonia_pid('IMC-PI',        mdl1, lambda1_pi), ...
          sintonia_pid('IMC-PID',       mdl1, lambda1_pid), ...
          sintonia_pid('CHR-servo-PI',  mdl1), ...
          sintonia_pid('CHR-servo-PID', mdl1), ...
          sintonia_pid('CHR-reg-PID',   mdl1), ...
          sintonia_pid('CHR-20-PID',    mdl1), ...
          sintonia_pid('ITAE-PI',       mdl1), ...
          sintonia_pid('ITAE-PID',      mdl1)};
lista2 = {sintonia_pid('SIMC-PI',  mdl2, lambda2), ...
          sintonia_pid('SIMC-PI',  mdl2, lambda2_rap), ...
          sintonia_pid('SIMC-PID', mdl2, lambda2)};
imprimir_tabela_pid('MALHA 1 - TK-101 (acao reversa) [Kp em %PWM/cm]', lista1);
imprimir_tabela_pid('MALHA 2 - TK-102 (acao direta, e2 = h2 - SP2) [Kp em %PWM/cm]', lista2);

% ---- 3. COMBINACOES TESTADAS EM MALHA FECHADA (SIMULINK - PLANTA NAO LINEAR)
combos = { ...
    struct('c1', lista1{1}, 'c2', lista2{1}, 'nome', 'IMC PI + SIMC PI [Rec.]'), ...
    struct('c1', lista1{2}, 'c2', lista2{3}, 'nome', 'IMC PID + SIMC PID'), ...
    struct('c1', lista1{4}, 'c2', lista2{2}, 'nome', 'CHR servo PID + SIMC rapido')};

cen = P.cen;
cen.sigma_ruido = sigma_ruido;
nC  = numel(combos);
res = cell(1, nC);  met1 = cell(1, nC);  met2 = cell(1, nC);
for i = 1:nC
    res{i}  = simular_malha(P, cen, combos{i}.c1, combos{i}.c2);
    met1{i} = indices_malha_fechada(res{i}.t, res{i}.sp1, res{i}.fen.h1, res{i}.fen.u1, cen.janela_Mp);
    met2{i} = indices_malha_fechada(res{i}.t, res{i}.sp2, res{i}.fen.h2, res{i}.fen.u2, cen.janela_Mp);
end

fprintf('=== 3. DESEMPENHO EM MALHA FECHADA (planta nao linear, ruido %.2f cm) ===\n', sigma_ruido);
fprintf('%-28s | Malha  |    IAE |     ITAE |    TV | Mp[%%] | %%t sat.\n', 'Controladores');
fprintf('-------------------------------------------------------------------------------\n');
sat1 = zeros(1, nC);  sat2 = zeros(1, nC);
for i = 1:nC
    sat1(i) = 100 * mean(res{i}.fen.u1 <= 0 | res{i}.fen.u1 >= 100);
    sat2(i) = 100 * mean(res{i}.fen.u2 <= 0 | res{i}.fen.u2 >= 100);
    fprintf('%-28s | TK-101 | %6.1f | %8.1f | %5.0f | %5.1f | %5.1f\n', combos{i}.nome, ...
        met1{i}.IAE, met1{i}.ITAE, met1{i}.TV, met1{i}.Mp, sat1(i));
    fprintf('%-28s | TK-102 | %6.1f | %8.1f | %5.0f | %5.1f | %5.1f\n', '', ...
        met2{i}.IAE, met2{i}.ITAE, met2{i}.TV, met2{i}.Mp, sat2(i));
end
fprintf('(TV = variacao total do PWM; %%t sat. = %% do tempo com a bomba em 0 ou 100 %%)\n\n');

% ---- 4. GRAFICOS
figure('Color', 'w', 'Name', 'Etapa 2 - Controle PID na planta teorica');
nomes = cellfun(@(c) c.nome, combos, 'UniformOutput', false);
sinais = {'h1', 'h2', 'u1', 'u2'};
titulos = {'TK-101: rastreamento de setpoint', 'TK-102: setpoint e rejeicao de q_{12}', ...
           'Esforco de controle - M-101', 'Esforco de controle - M-102'};
for k = 1:4
    subplot(2, 2, k); hold on;
    if k == 1, plot(res{1}.t, res{1}.sp1, 'k:', 'LineWidth', 1.4); end
    if k == 2, plot(res{1}.t, res{1}.sp2, 'k:', 'LineWidth', 1.4); end
    for i = 1:nC
        plot(res{i}.t, res{i}.fen.(sinais{k}), estilos{i}, 'Color', cores{i}, 'LineWidth', 1.5);
    end
    grid on; box on; xlabel('Tempo [s]'); title(titulos{k});
    if k <= 2
        ylabel(sprintf('Nivel h_%d [cm]', k)); ylim([0, P.hmax]);
        legend([{'Setpoint'}, nomes], 'Location', 'best');
    else
        ylabel(sprintf('u_%d [%% PWM]', k - 2)); ylim([-5, 105]);
    end
end

% ---- 5. CONTROLADORES QUE SEGUEM PARA AS PROXIMAS ETAPAS
c_rec1 = combos{1}.c1;   c_rec2 = combos{1}.c2;     % recomendado (1a combinacao)
c_agr1 = combos{3}.c1;   c_agr2 = combos{3}.c2;     % agressivo  (3a combinacao)

E2 = struct('lista1', {lista1}, 'lista2', {lista2}, 'combos', {combos}, ...
            'met1', {met1}, 'met2', {met2}, 'c_rec1', c_rec1, 'c_rec2', c_rec2, ...
            'c_agr1', c_agr1, 'c_agr2', c_agr2);
fprintf('Etapa 2 concluida (resultados em E2).\n');


%% ETAPA 3 - VALIDACAO DO MODELO (IDENTIFICACAO POR MINIMOS QUADRADOS)
% -------------------------------------------------------------------------
%  Identifica as funcoes de transferencia a partir dos ensaios na bancada:
%    TK-101: CSV do VTScada (degraus em M-101)  -> G11 = K e^(-theta s)/(tau s + 1)
%    TK-102: log do Arduino (esvaziamento)      -> G22 = -Ki2/s
%  e compara com o modelo fenomenologico rodando NO MESMO ENSAIO pelo
%  Simulink (diagrama AZUL). Ao final, o modelo MQ identificado e carregado
%  no diagrama LARANJA e conferido. Resultados em E3.
%
%  MQ integral (algoritmo base do Prof.):
%    tau dy/dt + y = K u_ef(t - theta),  u_ef = max(u - u_zm, 0)
%    y(t) - y(0) = -(1/tau) int(y) + (K/tau) int(u_ef(t - theta))
%  com varredura de theta e u_zm (escolhe o maior FIT).
% -------------------------------------------------------------------------
exigir_etapas({}, who);
close all;
D = P.dados;
cor_fen = [0.00 0.35 0.80];   cor_mq = [0.90 0.50 0.00];

% ---- CONFIGURACAO (mude aqui)
busca.uzm   = 25:1:36;        % Zonas mortas testadas para M-101 [%]
busca.theta = 0:0.5:10;       % Atrasos testados [s]
suav_TK101  = 1.0;            % Janela da media movel no nivel do VTScada [s]
calib.Cd    = 0.30:0.05:0.90; % Faixa p/ calibrar o modelo fenomenologico
calib.uzm   = 20:2:36;

% ---- 1. TK-101: LEITURA DOS DADOS DO VTSCADA
[t_raw, u_raw, y_raw] = ler_dados_vtscada(D.tk101_arquivo, D.tk101_col);
Ts_v   = median(diff(t_raw));
i0     = max(1, find(u_raw > 0 | y_raw > 0, 1, 'first') - 2);   % corta o repouso inicial
t1     = t_raw(i0:end) - t_raw(i0);
u1     = u_raw(i0:end);
y1_raw = y_raw(i0:end);
y1     = movmean(y1_raw, max(1, round(suav_TK101 / Ts_v)));

% ---- 2. TK-101: MQ INTEGRAL COM VARREDURA DE (u_zm, theta)
mapa_fit = nan(numel(busca.uzm), numel(busca.theta));
mq1 = struct('fit', -Inf);
for i = 1:numel(busca.uzm)
    u_ef = max(u1 - busca.uzm(i), 0);
    for j = 1:numel(busca.theta)
        d     = busca.theta(j);
        u_del = interp1(t1, u_ef, t1 - d, 'previous', 0);
        PHI   = [-cumtrapz(t1, y1), cumtrapz(t1, u_del)];
        if rank(PHI) < 2, continue; end
        th = PHI \ (y1 - y1(1));
        if th(1) <= 0 || th(2) <= 0, continue; end
        tau_c = 1 / th(1);
        K_c   = tau_c * th(2);
        ys    = y1(1) + lsim(tf(K_c, [tau_c, 1], 'OutputDelay', d), u_ef, t1);
        m     = metricas_ajuste(y1, ys);
        mapa_fit(i, j) = m.fit;
        if m.fit > mq1.fit
            mq1 = struct('K', K_c, 'tau', tau_c, 'theta', d, 'uzm', busca.uzm(i), ...
                         'fit', m.fit, 'rmse', m.rmse, 'y_sim', ys);
        end
    end
end
if ~isfinite(mq1.fit)
    error('O MQ nao encontrou parametros positivos. Revise as faixas em "busca".');
end
% Quanto o ajuste e sensivel a troca entre u_zm e theta
quase_otimo = mapa_fit >= mq1.fit - 1.0;              % ate 1 ponto de FIT do melhor
[iu, it]    = find(quase_otimo);
faixa_uzm   = [min(busca.uzm(iu)),   max(busca.uzm(iu))];
faixa_theta = [min(busca.theta(it)), max(busca.theta(it))];

% Concordancia com a leitura inteira do VTScada (resolucao D.tk101_resol)
y_quant     = D.tk101_resol * round(mq1.y_sim / D.tk101_resol);
leitura_ok  = abs(y1_raw - D.tk101_resol * round(y1_raw / D.tk101_resol)) < 1e-6;
concordancia = 100 * mean(y_quant(leitura_ok) == y1_raw(leitura_ok));

% ---- 3. TK-101: MODELO FENOMENOLOGICO NO MESMO ENSAIO (SIMULINK)
cen1 = struct('Tsim', t1(end), 'h1_0', 0, 'h2_0', 0, 'modo1', 0, 'modo2', 0, ...
              'uman1', [t1, u1], 'uman2', [0, 0]);
R1 = simular_malha(P, cen1);
y1_fen_nom = interp1(R1.t, R1.fen.h1, t1, 'linear', 'extrap');
m_fen_nom  = metricas_ajuste(y1, y1_fen_nom);

% Calibracao de Cd e u_zm1 (simulacao rapida so de TK-101)
best = struct('rmse', Inf);
for Cd_c = calib.Cd
    for uz_c = calib.uzm
        yh = sim_tk101_fen(t1, u1, P, Cd_c, uz_c);
        e  = sqrt(mean((y1 - yh).^2));
        if e < best.rmse, best = struct('rmse', e, 'Cd', Cd_c, 'uzm', uz_c, 'y', yh); end
    end
end
m_fen_cal = metricas_ajuste(y1, best.y);

% ---- 4. TK-102: ESVAZIAMENTO REGISTRADO PELO ARDUINO
if ~isfile(D.tk102_arquivo)
    error('Arquivo "%s" nao encontrado na pasta do projeto.', D.tk102_arquivo);
end
T2   = readtable(D.tk102_arquivo, 'VariableNamingRule', 'preserve');
t2r  = T2{:, 1};  V1_2 = T2{:, 2};  V2_2 = T2{:, 3};
sag  = V1_2 < D.tk102_Vsag;                         % afundamentos da fonte
Ta   = D.Ts_arduino;
t2u  = (0:Ta:floor(t2r(end) / Ta) * Ta)';
V2c  = interp1(t2r(~sag), V2_2(~sag), t2u, 'linear', 'extrap');
V2f  = movmean(movmedian(V2c, round(0.8 / Ta)), round(1.5 / Ta));
V2_0 = mean(V2_2((t2r >= D.tk102_vazio) & ~sag));   % tensao com tanque vazio
sens = diff(D.V_faixa) / P.hmax;                    % [V/cm]
h2_all = max(0, (V2f - V2_0) / sens);

idx_r = (t2u >= D.tk102_trecho(1)) & (t2u <= D.tk102_trecho(2));
t2    = t2u(idx_r) - t2u(find(idx_r, 1, 'first'));
h2    = h2_all(idx_r);
u2_ef = (D.tk102_u - P.u_zm2) * ones(size(t2));
Phi2  = -cumtrapz(t2, u2_ef);
Ki2_mq = Phi2 \ (h2 - h2(1));
y2_mq  = h2(1) - Ki2_mq * cumtrapz(t2, u2_ef);
m_tk102 = metricas_ajuste(h2, y2_mq);

L       = linearizar_planta(P, P.h10, P.h20);
y2_teo  = h2(1) - L.Ki2 * cumtrapz(t2, u2_ef);
m_tk102_teo = metricas_ajuste(h2, y2_teo);

% ---- 5. MODELO MQ FINAL E FUNCOES DE TRANSFERENCIA
mq = struct('K', mq1.K, 'tau', mq1.tau, 'theta', mq1.theta, 'uzm1', mq1.uzm, ...
            'uzm2', P.u_zm2, 'Ki2', Ki2_mq, 'fit1', mq1.fit, 'rmse1', mq1.rmse, ...
            'r2_2', m_tk102.r2, 'rmse2', m_tk102.rmse);
G11_mq = tf(mq.K, [mq.tau, 1], 'OutputDelay', mq.theta);
G21_mq = tf((P.A1 / P.A2) * mq.K / mq.tau, [mq.tau, 1, 0], 'OutputDelay', mq.theta);
G22_mq = tf(-mq.Ki2, [1, 0]);

% Modelo teorico tambem no nivel medio do ensaio (a planta e nao linear)
h_ens = mean(y1(y1 > P.h_zm1));
L_ens = linearizar_planta(P, h_ens, P.h20);

fprintf('=== ETAPA 3: IDENTIFICACAO POR MINIMOS QUADRADOS ===\n');
fprintf('TK-101 (VTScada, Ts = %.2f s): G11 = %.4f/(%.2f s + 1) e^(-%.1f s), u_zm = %d %%\n', ...
    Ts_v, mq.K, mq.tau, mq.theta, mq.uzm1);
fprintf('   FIT = %.1f %% | RMSE = %.3f cm | concordancia c/ leitura inteira = %.0f %%\n', ...
    mq1.fit, mq1.rmse, concordancia);
fprintf('   Ajustes a ate 1 ponto do melhor FIT: u_zm de %d a %d %%, theta de %.1f a %.1f s\n', ...
    faixa_uzm, faixa_theta);
fprintf('TK-102 (Arduino): G22 = -%.5f/s | R^2 = %.4f | RMSE = %.3f cm\n\n', ...
    mq.Ki2, m_tk102.r2, m_tk102.rmse);

fprintf('==========================================================================\n');
fprintf('  FUNCOES DE TRANSFERENCIA: MODELAGEM (ETAPA 1) x IDENTIFICADA (MQ)\n');
fprintf('==========================================================================\n');
fprintf('G11  Modelagem (h10 = %4.1f cm): %.4f/(%.2f s + 1)\n', L.h10, L.K1, L.tau1);
fprintf('     Modelagem (h  = %4.1f cm): %.4f/(%.2f s + 1)   [nivel medio do ensaio]\n', ...
    h_ens, L_ens.K1, L_ens.tau1);
fprintf('     MQ                       : %.4f/(%.2f s + 1) e^(-%.1f s)\n', mq.K, mq.tau, mq.theta);
fprintf('G21  Modelagem              : %.5f/(s(%.2f s + 1))\n', L.K21, L.tau1);
fprintf('     MQ                       : %.5f/(s(%.2f s + 1)) e^(-%.1f s)\n', ...
    (P.A1/P.A2) * mq.K / mq.tau, mq.tau, mq.theta);
fprintf('G22  Modelagem              : -%.5f/s\n', L.Ki2);
fprintf('     MQ                       : -%.5f/s\n', mq.Ki2);
fprintf('==========================================================================\n\n');

% ---- 6. CONFERENCIA DO DIAGRAMA LARANJA (modelo MQ dentro do Simulink)
P.mq = mq;
R1v  = simular_malha(P, cen1);
y1_mq_sl = interp1(R1v.t, R1v.mq.h1, t1, 'linear', 'extrap');
dif_sl   = sqrt(mean((y1_mq_sl - (mq1.y_sim - y1(1))).^2));
fprintf('Diagrama laranja x MQ (lsim): diferenca RMS = %.4f cm\n\n', dif_sl);

% ---- 7. GRAFICOS
figure('Color', 'w', 'Name', 'Etapa 3 - TK-101: dados reais x MQ x fenomenologico');
subplot(2,1,1);
stairs(t1, y1_raw, '-', 'Color', [0.65 0.65 0.65], 'LineWidth', 1.0); hold on;
plot(t1, y1, 'k-', 'LineWidth', 1.2);
plot(t1, mq1.y_sim, '-', 'Color', cor_mq, 'LineWidth', 2.0);
plot(t1, y1_fen_nom, '--', 'Color', cor_fen, 'LineWidth', 1.5);
plot(t1, best.y, ':', 'Color', cor_fen, 'LineWidth', 1.8);
grid on; box on; xlabel('Tempo ativo [s]'); ylabel('Nivel TK-101 [cm]');
title(sprintf('TK-101: MQ (FIT = %.1f%%) x fenomenologico nominal (%.1f%%) e calibrado (%.1f%%)', ...
    mq1.fit, m_fen_nom.fit, m_fen_cal.fit));
legend(sprintf('VTScada (resolucao %.0f cm)', D.tk101_resol), 'VTScada suavizado', ...
    sprintf('MQ: K=%.3f, \\tau=%.1fs, \\theta=%.1fs, u_{zm}=%d%%', mq.K, mq.tau, mq.theta, mq.uzm1), ...
    sprintf('Fenomenologico nominal (C_d=%.2f, u_{zm}=%.0f%%)', P.Cd, P.u_zm1), ...
    sprintf('Fenomenologico calibrado (C_d=%.2f, u_{zm}=%d%%)', best.Cd, best.uzm), ...
    'Location', 'northwest');
subplot(2,1,2);
stairs(t1, u1, 'k-', 'LineWidth', 1.5); hold on;
yline(mq.uzm1, '--', sprintf('Zona morta MQ (%d%%)', mq.uzm1), 'Color', cor_mq);
grid on; box on; ylim([-5, 105]); xlabel('Tempo ativo [s]'); ylabel('PWM M-101 [%]');
title('Degraus aplicados em M-101');

figure('Color', 'w', 'Name', 'Etapa 3 - Sensibilidade do MQ a u_zm e theta');
imagesc(busca.theta, busca.uzm, mapa_fit); axis xy; colorbar;
hold on; plot(mq.theta, mq.uzm1, 'kp', 'MarkerSize', 14, 'MarkerFaceColor', 'w');
contour(busca.theta, busca.uzm, mapa_fit, [mq1.fit - 1, mq1.fit - 1], 'k--', 'LineWidth', 1.2);
xlabel('\theta testado [s]'); ylabel('u_{zm} testado [%]');
title('FIT [%] do MQ em TK-101 (tracejado: ate 1 ponto do melhor)');

figure('Color', 'w', 'Name', 'Etapa 3 - TK-102: esvaziamento (Arduino)');
plot(t2u, h2_all, 'Color', [0.65 0.65 0.65], 'LineWidth', 1.0); hold on;
plot(t2 + D.tk102_trecho(1), h2, 'k-', 'LineWidth', 1.6);
plot(t2 + D.tk102_trecho(1), y2_mq, '-', 'Color', cor_mq, 'LineWidth', 2.0);
plot(t2 + D.tk102_trecho(1), y2_teo, '--', 'Color', cor_fen, 'LineWidth', 1.6);
grid on; box on; xlabel('Tempo [s]'); ylabel('Nivel TK-102 [cm]');
title(sprintf('TK-102: M-102 = %.0f%% | MQ R^2 = %.4f', D.tk102_u, m_tk102.r2));
legend('Arduino (filtrado)', 'Trecho usado', sprintf('MQ: K_{i2} = %.5f', mq.Ki2), ...
    sprintf('Modelagem: K_{i2} = %.5f', L.Ki2), 'Location', 'northeast');

figure('Color', 'w', 'Name', 'Etapa 3 - Funcoes de transferencia (degrau unitario)');
subplot(1,2,1);
ts1 = (0:0.2:250)';
plot(ts1, step(L.G11, ts1), '--', 'Color', cor_fen, 'LineWidth', 1.6); hold on;
plot(ts1, step(L_ens.G11, ts1), ':', 'Color', cor_fen, 'LineWidth', 1.8);
plot(ts1, step(G11_mq, ts1), '-', 'Color', cor_mq, 'LineWidth', 2.0);
grid on; xlabel('Tempo [s]'); ylabel('\Delta h_1 [cm / %PWM]'); title('G_{11}(s)');
legend(sprintf('Modelagem (%.0f cm)', L.h10), sprintf('Modelagem (%.1f cm)', h_ens), ...
    'MQ', 'Location', 'southeast');
subplot(1,2,2);
ts2 = (0:0.2:120)';
plot(ts2, step(L.G22, ts2), '--', 'Color', cor_fen, 'LineWidth', 1.6); hold on;
plot(ts2, step(G22_mq, ts2), '-', 'Color', cor_mq, 'LineWidth', 2.0);
grid on; xlabel('Tempo [s]'); ylabel('\Delta h_2 [cm / %PWM]'); title('G_{22}(s)');
legend('Modelagem', 'MQ', 'Location', 'southwest');


E3 = struct('mq', mq, 'G11_mq', G11_mq, 'G21_mq', G21_mq, 'G22_mq', G22_mq, 'mq1', mq1, ...
            'mapa_fit', mapa_fit, 't1', t1, 'u1', u1, 'y1', y1, 'y1_raw', y1_raw, ...
            'y1_fen_nom', y1_fen_nom, 'best', best, 'm_fen_nom', m_fen_nom, ...
            'm_fen_cal', m_fen_cal, 't2', t2, 'h2', h2, 'y2_mq', y2_mq, 'y2_teo', y2_teo, ...
            'm_tk102', m_tk102, 'm_tk102_teo', m_tk102_teo, 'h_ens', h_ens);
fprintf('Etapa 3 concluida (resultados em E3; P.mq atualizado).\n');


%% ETAPA 4 - VALIDACOES (MODELO TEORICO x MODELO REAL)
% -------------------------------------------------------------------------
%  1) Metricas de ajuste em malha aberta (FIT, VAF, R^2, RMSE, MAE);
%  2) Discrepancia em frequencia |Delta_m(jw)| entre as FTs teoricas e MQ;
%  3) Robustez (GM, PM, Ms) dos PIDs da Etapa 2 e do CLP atual nas duas
%     plantas lineares;
%  4) Validacao cruzada em malha fechada: cada par de PIDs roda UMA vez no
%     Simulink e atua ao mesmo tempo no diagrama AZUL (teorico) e no
%     LARANJA (MQ) -> mostra o quanto a sintonia teorica se mantem na real.
%  Resultados em E4.
% -------------------------------------------------------------------------
exigir_etapas({'E1', 'E2', 'E3'}, who);
close all;
L = E1.L;
c_rec1 = E2.c_rec1;  c_rec2 = E2.c_rec2;  c_agr1 = E2.c_agr1;  c_agr2 = E2.c_agr2;
mq = E3.mq;  P.mq = mq;  mq1 = E3.mq1;
G11_mq = E3.G11_mq;  G21_mq = E3.G21_mq;  G22_mq = E3.G22_mq;
y1 = E3.y1;  h2 = E3.h2;  y2_mq = E3.y2_mq;
m_fen_nom = E3.m_fen_nom;  m_fen_cal = E3.m_fen_cal;  m_tk102_teo = E3.m_tk102_teo;

% ---- CONFIGURACAO (mude aqui)
w     = logspace(-3, 1, 800);   % grade de frequencias [rad/s]
Ms_max = 2.0;                   % meta: pico de sensibilidade
PM_min = 45;                    % meta: margem de fase [graus]

% ---- 1. METRICAS EM MALHA ABERTA
m_mq1  = metricas_ajuste(y1, mq1.y_sim);
m_mq2  = metricas_ajuste(h2, y2_mq);
linhas = {'TK-101 | MQ',                       m_mq1;
          'TK-101 | Fenomenologico nominal',   m_fen_nom;
          'TK-101 | Fenomenologico calibrado', m_fen_cal;
          'TK-102 | MQ',                       m_mq2;
          'TK-102 | Modelagem',                m_tk102_teo};
fprintf('=====================================================================================\n');
fprintf('  1. MALHA ABERTA: AJUSTE AOS DADOS REAIS\n');
fprintf('=====================================================================================\n');
fprintf('%-36s | FIT [%%] | VAF [%%] |   R^2  | RMSE [cm] | MAE [cm]\n', 'Processo | Modelo');
fprintf('-------------------------------------------------------------------------------------\n');
for i = 1:size(linhas, 1)
    m = linhas{i, 2};
    fprintf('%-36s | %7.2f | %7.2f | %6.3f | %9.3f | %8.3f\n', linhas{i, 1}, ...
        m.fit, m.vaf, m.r2, m.rmse, m.mae);
end
fprintf('Razao theta/tau (MQ): %.3f\n\n', mq.theta / mq.tau);

% ---- 2. DISCREPANCIA EM FREQUENCIA ENTRE OS MODELOS
Dm = @(Gt, Gr) abs((squeeze(freqresp(Gr, w)) - squeeze(freqresp(Gt, w))) ./ squeeze(freqresp(Gt, w)));
Dm11 = Dm(L.G11, G11_mq);
Dm21 = Dm(L.G21, G21_mq);
Dm22 = Dm(L.G22, G22_mq);
w_100 = w(find(Dm11 > 1, 1, 'first'));
if isempty(w_100), w_100 = NaN; end

% ---- 3. ROBUSTEZ DOS CONTROLADORES NAS DUAS PLANTAS
ctrl = { struct('c1', c_rec1, 'c2', c_rec2, 'nome', 'Etapa 2 recomendado'), ...
         struct('c1', P.clp1, 'c2', P.clp2, 'nome', 'CLP Delta atual'), ...
         struct('c1', c_agr1, 'c2', c_agr2, 'nome', 'Etapa 2 agressivo') };
nC = numel(ctrl);
rob = cell(nC, 4);       % {teo malha1, teo malha2, mq malha1, mq malha2}
fprintf('=====================================================================================\n');
fprintf('  3. ROBUSTEZ (metas: Ms <= %.1f e PM >= %d graus)\n', Ms_max, PM_min);
fprintf('=====================================================================================\n');
fprintf('%-22s | Planta | TK-101: GM[dB] PM[o]   Ms | TK-102: GM[dB] PM[o]   Ms\n', 'Controlador');
fprintf('-------------------------------------------------------------------------------------\n');
for i = 1:nC
    rob{i,1} = robustez_frequencia(ctrl{i}.c1, L.G11,   w);
    rob{i,2} = robustez_frequencia(ctrl{i}.c2, -L.G22,  w);
    rob{i,3} = robustez_frequencia(ctrl{i}.c1, G11_mq,  w);
    rob{i,4} = robustez_frequencia(ctrl{i}.c2, -G22_mq, w);
    fprintf('%-22s | Teor.  | %s | %s\n', ctrl{i}.nome, texto_robustez(rob{i,1}), texto_robustez(rob{i,2}));
    fprintf('%-22s | MQ     | %s | %s\n', '',           texto_robustez(rob{i,3}), texto_robustez(rob{i,4}));
end
fprintf('\n');

% ---- 4. VALIDACAO CRUZADA EM MALHA FECHADA (DIAGRAMAS AZUL E LARANJA JUNTOS)
cen = P.cen;
res = cell(1, nC);  idx = cell(nC, 4);   % {fen h1, fen h2, mq h1, mq h2}
for i = 1:nC
    res{i} = simular_malha(P, cen, ctrl{i}.c1, ctrl{i}.c2);
    r = res{i};
    idx{i,1} = indices_malha_fechada(r.t, r.sp1, r.fen.h1, r.fen.u1, cen.janela_Mp);
    idx{i,2} = indices_malha_fechada(r.t, r.sp2, r.fen.h2, r.fen.u2, cen.janela_Mp);
    idx{i,3} = indices_malha_fechada(r.t, r.sp1, r.mq.h1,  r.mq.u1,  cen.janela_Mp);
    idx{i,4} = indices_malha_fechada(r.t, r.sp2, r.mq.h2,  r.mq.u2,  cen.janela_Mp);
end
nomes_ctrl = cellfun(@(c) c.nome, ctrl, 'UniformOutput', false);
imprimir_indices('4a. PLANTA TEORICA (diagrama azul)', nomes_ctrl, idx(:,1), idx(:,2));
imprimir_indices('4b. PLANTA MQ (diagrama laranja)',   nomes_ctrl, idx(:,3), idx(:,4));

% ---- 5. GRAFICOS
figure('Color', 'w', 'Name', 'Etapa 4 - Discrepancia entre modelos em frequencia');
subplot(1,2,1);
loglog(w, abs(squeeze(freqresp(L.G11, w))), '--', 'Color', cor_fen, 'LineWidth', 1.6); hold on;
loglog(w, abs(squeeze(freqresp(G11_mq, w))), '-', 'Color', cor_mq, 'LineWidth', 1.8);
loglog(w, abs(squeeze(freqresp(L.G22, w))), '--', 'Color', cor_fen, 'LineWidth', 1.0);
loglog(w, abs(squeeze(freqresp(G22_mq, w))), '-', 'Color', cor_mq, 'LineWidth', 1.0);
grid on; xlabel('\omega [rad/s]'); ylabel('|G(j\omega)|');
title('Bode (modulo): G_{11} (grosso) e G_{22} (fino)');
legend('Teorica', 'MQ', 'Location', 'southwest');
subplot(1,2,2);
semilogx(w, 100*Dm11, 'LineWidth', 1.6); hold on;
semilogx(w, 100*Dm21, '-.', 'LineWidth', 1.4);
semilogx(w, 100*Dm22, '--', 'LineWidth', 1.4);
yline(100, 'k:', '100 %', 'HandleVisibility', 'off');
grid on; xlabel('\omega [rad/s]'); ylabel('|\Delta_m(j\omega)| [%]');
title('Erro multiplicativo MQ x teorico');
legend('G_{11}', 'G_{21}', 'G_{22}', 'Location', 'northwest');

figure('Color', 'w', 'Name', 'Etapa 4 - Mesmo PID na planta teorica (azul) e MQ (laranja)');
r = res{1};
pares = {'h1', 'sp1', 'TK-101'; 'h2', 'sp2', 'TK-102'};
for mlh = 1:2
    subplot(2,2,mlh);
    plot(r.t, r.(pares{mlh,2}), 'k:', 'LineWidth', 1.4); hold on;
    plot(r.t, r.fen.(pares{mlh,1}), '-', 'Color', cor_fen, 'LineWidth', 1.7);
    plot(r.t, r.mq.(pares{mlh,1}),  '-', 'Color', cor_mq,  'LineWidth', 1.7);
    grid on; ylim([0, P.hmax]); xlabel('Tempo [s]'); ylabel(sprintf('h_%d [cm]', mlh));
    title(sprintf('%s - %s', pares{mlh,3}, ctrl{1}.nome));
    legend('Setpoint', 'Planta teorica', 'Planta MQ', 'Location', 'best');
    subplot(2,2,mlh+2);
    stairs(r.t, r.fen.(sprintf('u%d', mlh)), '-', 'Color', cor_fen, 'LineWidth', 1.4); hold on;
    stairs(r.t, r.mq.(sprintf('u%d', mlh)),  '-', 'Color', cor_mq,  'LineWidth', 1.4);
    grid on; ylim([-5, 105]); xlabel('Tempo [s]'); ylabel(sprintf('u_%d [%%]', mlh));
    title(sprintf('PWM M-10%d', mlh));
end

figure('Color', 'w', 'Name', 'Etapa 4 - IAE teorico x MQ por controlador');
nomes = cellfun(@(c) c.nome, ctrl, 'UniformOutput', false);
for mlh = 1:2
    subplot(1,2,mlh);
    v = [cellfun(@(x) x.IAE, idx(:, mlh)), cellfun(@(x) x.IAE, idx(:, mlh + 2))];
    hb = bar(v);  hb(1).FaceColor = cor_fen;  hb(2).FaceColor = cor_mq;
    set(gca, 'XTickLabel', nomes); xtickangle(15); grid on;
    ylabel('IAE [cm\cdots]'); title(sprintf('TK-10%d', mlh));
    legend('Planta teorica', 'Planta MQ', 'Location', 'northwest');
end


E4 = struct('ctrl', {ctrl}, 'rob', {rob}, 'idx', {idx}, 'm_mq1', m_mq1, ...
            'm_mq2', m_mq2, 'w_100', w_100);
fprintf('Etapa 4 concluida (resultados em E4).\n');


%% ETAPA 5 - FINAL: SINTONIA NO MODELO REAL, PARAMETROS DO CLP E RESUMO
% -------------------------------------------------------------------------
%  1) Refaz a sintonia sobre o modelo identificado (MQ, Etapa 3);
%  2) Escolhe os PIDs recomendados e confere a robustez;
%  3) Compara em malha fechada (Simulink, diagramas azul e laranja):
%     recomendado x CLP atual x sintonia teorica da Etapa 2;
%  4) Imprime os parametros para gravar no CLP Delta (ISPSoft);
%  5) Compara com um ensaio REAL de malha fechada, se o arquivo existir;
%  6) Resumo de todas as etapas.
%  Resultados em E5.
% -------------------------------------------------------------------------
exigir_etapas({'E1', 'E2', 'E3', 'E4'}, who);
close all;
P.mq = E3.mq;  mq = E3.mq;
cores = {[0.10 0.60 0.10], [0.75 0.00 0.75], cor_fen};

% ---- CONFIGURACAO (mude aqui)
lambda1_pid = 17.0;    % Malha 1: IMC-PID sobre o MQ [s]
lambda1_pi  = 25.0;    % Malha 1: IMC-PI sobre o MQ [s]
lambda2     = 15.0;    % Malha 2: SIMC sobre o MQ [s]
lambda2_rap = 8.0;     % Malha 2: SIMC rapido [s]
theta2      = P.theta2_nom;   % TK-102: o ensaio de esvaziamento nao mede atraso
Ms_max = 2.0;  PM_min = 45;
w = logspace(-3, 1, 800);

% Ensaio REAL em malha fechada (export do VTScada). Deixe '' se nao houver.
% Colunas: tempo, setpoint, MV (PWM) e PV (nivel) de cada malha.
ens_real.arquivo1 = 'dados_malha_fechada_tk101.csv';
ens_real.col1     = struct('t', 1, 'sp', 4, 'mv', 5, 'pv', 6);
ens_real.arquivo2 = 'dados_malha_fechada_tk102.csv';
ens_real.col2     = struct('t', 1, 'sp', 4, 'mv', 5, 'pv', 6);
ens_real.c1 = P.clp1;      % PIDs que estavam gravados no CLP durante o ensaio
ens_real.c2 = P.clp2;

% ---- 1. SINTONIA SOBRE O MODELO IDENTIFICADO (MQ)
mdl1 = struct('K', mq.K, 'tau', mq.tau, 'theta', mq.theta);
mdl2 = struct('Ki', mq.Ki2, 'theta', theta2);
lista1 = {sintonia_pid('IMC-PID', mdl1, lambda1_pid), ...
          sintonia_pid('IMC-PI',  mdl1, lambda1_pi)};
if mq.theta > 0
    lista1 = [lista1, {sintonia_pid('CHR-servo-PID', mdl1), sintonia_pid('ITAE-PID', mdl1)}];
end
lista2 = {sintonia_pid('SIMC-PI', mdl2, lambda2), ...
          sintonia_pid('SIMC-PI', mdl2, lambda2_rap), ...
          sintonia_pid('SIMC-PID', mdl2, lambda2)};
for i = 1:numel(lista1), lista1{i}.nome = [lista1{i}.nome ' - MQ']; end
for i = 1:numel(lista2), lista2{i}.nome = [lista2{i}.nome ' - MQ']; end
imprimir_tabela_pid('MALHA 1 - TK-101 SOBRE O MODELO MQ (acao reversa)', ...
    [lista1, {P.clp1, E2.c_rec1}]);
imprimir_tabela_pid('MALHA 2 - TK-102 SOBRE O MODELO MQ (acao direta, e2 = h2 - SP2)', ...
    [lista2, {P.clp2, E2.c_rec2}]);

% ---- 2. ESCOLHA E ROBUSTEZ
c_fin1 = lista1{1};   c_fin2 = lista2{1};
r1 = robustez_frequencia(c_fin1, E3.G11_mq,  w);
r2 = robustez_frequencia(c_fin2, -E3.G22_mq, w);
fprintf('Escolhidos: %s | %s\n', c_fin1.nome, c_fin2.nome);
fprintf('                 GM[dB]  PM[o]    Ms\n');
fprintf('TK-101: %s -> %s\n', texto_robustez(r1), ...
    ternario(~r1.estavel, 'INSTAVEL', ternario(r1.Ms <= Ms_max && r1.PM_deg >= PM_min, 'OK', 'ATENCAO')));
fprintf('TK-102: %s -> %s\n\n', texto_robustez(r2), ...
    ternario(~r2.estavel, 'INSTAVEL', ternario(r2.Ms <= Ms_max && r2.PM_deg >= PM_min, 'OK', 'ATENCAO')));

% ---- 3. MALHA FECHADA: RECOMENDADO x CLP ATUAL x ETAPA 2 (Simulink)
ctrl = { struct('c1', c_fin1,    'c2', c_fin2,    'nome', 'Recomendado (MQ)'), ...
         struct('c1', P.clp1,    'c2', P.clp2,    'nome', 'CLP Delta atual'), ...
         struct('c1', E2.c_rec1, 'c2', E2.c_rec2, 'nome', 'Etapa 2 (teorico)') };
nC = numel(ctrl);
cen = P.cen;
res = cell(1, nC);  idx = cell(nC, 2);  idx_fen = cell(nC, 2);
for i = 1:nC
    res{i} = simular_malha(P, cen, ctrl{i}.c1, ctrl{i}.c2);
    r = res{i};
    idx{i,1}     = indices_malha_fechada(r.t, r.sp1, r.mq.h1,  r.mq.u1,  cen.janela_Mp);
    idx{i,2}     = indices_malha_fechada(r.t, r.sp2, r.mq.h2,  r.mq.u2,  cen.janela_Mp);
    idx_fen{i,1} = indices_malha_fechada(r.t, r.sp1, r.fen.h1, r.fen.u1, cen.janela_Mp);
    idx_fen{i,2} = indices_malha_fechada(r.t, r.sp2, r.fen.h2, r.fen.u2, cen.janela_Mp);
end
nomes_ctrl = cellfun(@(c) c.nome, ctrl, 'UniformOutput', false);
imprimir_indices('3a. PLANTA TEORICA (diagrama azul)', nomes_ctrl, idx_fen(:,1), idx_fen(:,2));
imprimir_indices('3b. PLANTA MQ (diagrama laranja)',   nomes_ctrl, idx(:,1),     idx(:,2));

% ---- 4. PARAMETROS PARA O CLP DELTA (ISPSOFT)
fprintf('*************************************************************************************\n');
fprintf('  4. PARAMETROS PARA GRAVAR NO CLP DELTA (ISPSoft) - forma Kp + Ki/s + Kd s\n');
fprintf('*************************************************************************************\n');
imprimir_clp('Malha 1 - TK-101 (M-101)', 'REVERSA (e = SP - PV)', c_fin1, P.clp1, P.Ts);
imprimir_clp('Malha 2 - TK-102 (M-102)', 'DIRETA  (e = PV - SP)', c_fin2, P.clp2, P.Ts);
fprintf('  Comuns: saida 0-100 %% PWM | anti-windup ligado | derivada na PV, Tf = Td/8\n');
fprintf('*************************************************************************************\n\n');

% ---- 5. ENSAIO REAL EM MALHA FECHADA (SE EXISTIR)
tem_real = ~isempty(ens_real.arquivo1) && isfile(ens_real.arquivo1);
if tem_real
    [tr1, sp1r, mv1r, pv1r] = ler_malha_fechada(ens_real.arquivo1, ens_real.col1);
    if ~isempty(ens_real.arquivo2) && isfile(ens_real.arquivo2)
        [tr2, sp2r, mv2r, pv2r] = ler_malha_fechada(ens_real.arquivo2, ens_real.col2);
    else
        tr2 = tr1; pv2r = nan(size(tr1)); mv2r = nan(size(tr1));
        sp2r = P.cen.h2_0 * ones(size(tr1));
    end
    cenR = struct('Tsim', tr1(end), 'h1_0', pv1r(1), 'h2_0', ...
        ternario(all(isnan(pv2r)), P.cen.h2_0, pv2r(1)), ...
        'sp1', so_mudancas(tr1, sp1r), 'sp2', so_mudancas(tr2, sp2r), ...
        'janela_Mp', P.cen.janela_Mp);
    RR = simular_malha(P, cenR, ens_real.c1, ens_real.c2);
    h1_fen = interp1(RR.t, RR.fen.h1, tr1, 'linear', 'extrap');
    h1_mq  = interp1(RR.t, RR.mq.h1,  tr1, 'linear', 'extrap');
    mR_fen = metricas_ajuste(pv1r, h1_fen);  mR_mq = metricas_ajuste(pv1r, h1_mq);
    iae_real = trapz(tr1, abs(sp1r - pv1r));
    fprintf('=== 5. ENSAIO REAL DE MALHA FECHADA (TK-101) ===\n');
    fprintf('IAE real = %.1f | FIT simulacao teorica = %.1f %% | FIT simulacao MQ = %.1f %%\n\n', ...
        iae_real, mR_fen.fit, mR_mq.fit);

    figure('Color', 'w', 'Name', 'Etapa 5 - Ensaio real em malha fechada');
    subplot(2,1,1);
    stairs(tr1, sp1r, 'k:', 'LineWidth', 1.4); hold on;
    plot(tr1, pv1r, 'k-', 'LineWidth', 1.6);
    plot(tr1, h1_fen, '--', 'Color', cor_fen, 'LineWidth', 1.5);
    plot(tr1, h1_mq,  '-',  'Color', cor_mq,  'LineWidth', 1.8);
    grid on; xlabel('Tempo [s]'); ylabel('h_1 [cm]');
    title(sprintf('TK-101 real x simulado (FIT teorico %.1f%%, MQ %.1f%%)', mR_fen.fit, mR_mq.fit));
    legend('Setpoint', 'Bancada', 'Simulink teorico', 'Simulink MQ', 'Location', 'best');
    subplot(2,1,2);
    stairs(tr1, mv1r, 'k-', 'LineWidth', 1.4); hold on;
    stairs(RR.t, RR.fen.u1, '--', 'Color', cor_fen, 'LineWidth', 1.2);
    stairs(RR.t, RR.mq.u1,  '-',  'Color', cor_mq,  'LineWidth', 1.4);
    grid on; ylim([-5, 105]); xlabel('Tempo [s]'); ylabel('u_1 [%]');
    legend('Bancada', 'Simulink teorico', 'Simulink MQ', 'Location', 'best');
else
    fprintf('=== 5. ENSAIO REAL DE MALHA FECHADA: arquivo "%s" nao encontrado ===\n\n', ...
        ens_real.arquivo1);
end

% ---- 6. GRAFICOS
figure('Color', 'w', 'Name', 'Etapa 5 - PIDs na planta MQ (modelo real)');
tit = {'TK-101: setpoint', 'TK-102: setpoint e rejeicao de q_{12}', 'PWM M-101', 'PWM M-102'};
sinais = {'h1', 'h2', 'u1', 'u2'};  spn = {'sp1', 'sp2'};
for k = 1:4
    subplot(2,2,k); hold on;
    if k <= 2, plot(res{1}.t, res{1}.(spn{k}), 'k:', 'LineWidth', 1.4); end
    for i = 1:nC
        plot(res{i}.t, res{i}.mq.(sinais{k}), '-', 'Color', cores{i}, 'LineWidth', 1.5);
    end
    grid on; box on; xlabel('Tempo [s]'); title(tit{k});
    if k <= 2
        ylim([0, P.hmax]); ylabel(sprintf('h_%d [cm]', k));
        legend([{'Setpoint'}, cellfun(@(c) c.nome, ctrl, 'UniformOutput', false)], 'Location', 'best');
    else
        ylim([-5, 105]); ylabel(sprintf('u_%d [%%]', k - 2));
    end
end

figure('Color', 'w', 'Name', 'Etapa 5 - PID recomendado: planta teorica x MQ');
r = res{1};
for mlh = 1:2
    subplot(1,2,mlh);
    plot(r.t, r.(spn{mlh}), 'k:', 'LineWidth', 1.4); hold on;
    plot(r.t, r.fen.(sinais{mlh}), '-', 'Color', cor_fen, 'LineWidth', 1.7);
    plot(r.t, r.mq.(sinais{mlh}),  '-', 'Color', cor_mq,  'LineWidth', 1.7);
    grid on; ylim([0, P.hmax]); xlabel('Tempo [s]'); ylabel(sprintf('h_%d [cm]', mlh));
    title(sprintf('TK-10%d - %s', mlh, ctrl{1}.nome));
    legend('Setpoint', 'Diagrama azul (teorico)', 'Diagrama laranja (MQ)', 'Location', 'best');
end

% ---- 7. RESUMO DE TODAS AS ETAPAS
fprintf('=====================================================================================\n');
fprintf('  RESUMO DO PROJETO\n');
fprintf('=====================================================================================\n');
fprintf('Etapa 1 | G11 teorica (h=%4.1f cm) : %.4f/(%.2f s + 1)\n', E1.L.h10, E1.L.K1, E1.L.tau1);
fprintf('        | G22 teorica              : -%.5f/s\n', E1.L.Ki2);
fprintf('        | PWM minimo M-101         : %.1f %%  | RGA lambda11 = %.2f\n', E1.u1_min, mean(E1.lambda11));
fprintf('Etapa 2 | PID teorico              : %s | %s\n', E2.c_rec1.nome, E2.c_rec2.nome);
fprintf('Etapa 3 | G11 MQ                   : %.4f/(%.2f s + 1) e^(-%.1f s)  (FIT %.1f %%)\n', ...
    mq.K, mq.tau, mq.theta, mq.fit1);
fprintf('        | G22 MQ                   : -%.5f/s  (R^2 %.4f)\n', mq.Ki2, mq.r2_2);
fprintf('Etapa 4 | IAE TK-101 do PID teorico: %.1f na planta teorica -> %.1f na MQ\n', ...
    E4.idx{1,1}.IAE, E4.idx{1,3}.IAE);
fprintf('Etapa 5 | PID final                : %s | %s\n', c_fin1.nome, c_fin2.nome);
fprintf('        | IAE na planta MQ         : TK-101 %.1f | TK-102 %.1f (CLP atual: %.1f | %.1f)\n', ...
    idx{1,1}.IAE, idx{1,2}.IAE, idx{2,1}.IAE, idx{2,2}.IAE);
fprintf('        | Ms                       : TK-101 %.2f | TK-102 %.2f\n', r1.Ms, r2.Ms);
fprintf('=====================================================================================\n\n');


E5 = struct('c_fin1', c_fin1, 'c_fin2', c_fin2, 'r1', r1, 'r2', r2, ...
            'idx', {idx}, 'idx_fen', {idx_fen}, 'tem_real', tem_real);
fprintf('Etapa 5 concluida (resultados em E5).\n');

%% EXTRA - DEIXAR O SIMULINK PRONTO PARA RODAR PELO BOTAO "RUN"
% -------------------------------------------------------------------------
%  As etapas rodam o Simulink sozinhas. Esta secao serve para abrir o
%  tanques_simu.slx e apertar Run dentro do proprio Simulink (por exemplo,
%  para olhar os sinais com Scopes). Ela grava todas as variaveis no
%  workspace do modelo usando o cenario padrao (P.cen) e os PIDs mais
%  recentes que existirem: Etapa 5 (final) > Etapa 2 (teorico) > manual.
% -------------------------------------------------------------------------
exigir_etapas({}, who);
if exist('E5', 'var')
    c1_run = E5.c_fin1;  c2_run = E5.c_fin2;  fonte = 'Etapa 5 (final)';
elseif exist('E2', 'var')
    c1_run = E2.c_rec1;  c2_run = E2.c_rec2;  fonte = 'Etapa 2 (teorico)';
else
    c1_run = [];  c2_run = [];  fonte = 'nenhum (modo manual)';
end
cen_run = P.cen;
if isempty(c1_run), cen_run.modo1 = 0; cen_run.modo2 = 0; end
v_run = variaveis_simulink(P, cen_run, c1_run, c2_run);

load_system(P.modelo);
set_param(P.modelo, 'StopTime', 'Tsim', 'ZeroCrossControl', 'DisableAll');
ws = get_param(P.modelo, 'ModelWorkspace');
campos = fieldnames(v_run);
for i = 1:numel(campos)
    assignin(ws, campos{i}, v_run.(campos{i}));
end
open_system(P.modelo);
fprintf('Simulink "%s" pronto: PIDs de %s, Tsim = %.0f s. Aperte Run no modelo.\n', ...
    P.modelo, fonte, cen_run.Tsim);
fprintf('Sinais gravados no workspace: h1_fen, h2_fen, u1_fen, u2_fen, h1_mq, ...\n');


%% FUNCOES DO PROJETO (nao precisa rodar esta parte: as etapas chamam)
% -------------------------------------------------------------------------
function exigir_etapas(necessarias, vars)
% Confere se as secoes anteriores ja foram rodadas
    faltam = setdiff([{'P'}, necessarias], vars);
    if ~isempty(faltam)
        error(['Falta rodar antes: %s  (a secao 0 cria P; a Etapa N cria EN).'], ...
              strjoin(faltam, ', '));
    end
end

function [v, cen, mq, mq_valido] = variaveis_simulink(P, cen, c1, c2)
% VARIAVEIS_SIMULINK  Todas as variaveis que o tanques_simu.slx precisa
%   Usada por simular_malha e pela secao EXTRA (botao Run do Simulink).
% ---- 1. VALORES PADRAO DO ENSAIO
if nargin < 3 || isempty(c1), c1 = criar_pid(0, Inf, 0, 'manual'); end
if nargin < 4 || isempty(c2), c2 = criar_pid(0, Inf, 0, 'manual'); end
cen = completar(cen, 'modo1', 1);
cen = completar(cen, 'modo2', 1);
cen = completar(cen, 'sigma_ruido', 0);
cen = completar(cen, 'sp1', [0, cen.h1_0]);
cen = completar(cen, 'sp2', [0, cen.h2_0]);

% ---- 2. MODELO MQ (ETAPA 3) - OU SUBSTITUTO ENQUANTO NAO IDENTIFICADO
[mq, mq_valido] = obter_mq(P);

% ---- 3. CONDICOES DE EQUILIBRIO (partida sem solavanco nos dois diagramas)
% Fenomenologico
if cen.h1_0 > P.h_zm1
    q12_fen = P.C12 * sqrt(cen.h1_0 - P.h_zm1 + P.h_queda);
else
    q12_fen = 0;
end
u1eq_fen = P.u_zm1 + q12_fen / P.Kb_pwm1;
u2eq_fen = P.u_zm2 + q12_fen / P.Kb_pwm2;
% MQ: TK-101 em forma absoluta (h1 = K*max(u1 - uzm1, 0) em regime).
% Vazao para TK-102: valor fisico no nivel inicial + inclinacao do MQ,
%   q12 = q12_ref + (A1/tau)*(h1 - h1_ref)
% (o MQ foi identificado entre 0 e 6 cm; extrapolar q12 = A1*h1/tau para
%  niveis maiores daria vazoes que a M-102 nao consegue retirar)
u1eq_mq = mq.uzm1 + cen.h1_0 / mq.K;
u2eq_mq = mq.uzm2 + (q12_fen / P.A2) / mq.Ki2;

cen = completar(cen, 'uman1', [0, u1eq_fen]);
cen = completar(cen, 'uman2', [0, u2eq_fen]);

% Entrada inicial efetiva do atraso de transporte do modelo MQ
if cen.modo1 == 1, u1_ini_mq = u1eq_mq; else, u1_ini_mq = cen.uman1(1, 2); end

% ---- 4. VARIAVEIS ENVIADAS AO SIMULINK
v = struct();
for nome = {'A1','A2','hmax','C12','h_zm1','h_queda','Kb_pwm1','Kb_pwm2', ...
            'u_zm1','u_zm2','Ts'}
    v.(nome{1}) = P.(nome{1});
end
v.Tsim   = cen.Tsim;
v.h1_0   = cen.h1_0;     v.h2_0  = cen.h2_0;
v.modo1  = cen.modo1;    v.modo2 = cen.modo2;
v.sp1    = cen.sp1;      v.sp2   = cen.sp2;
v.uman1  = cen.uman1;    v.uman2 = cen.uman2;
v.sigma_ruido = cen.sigma_ruido;
% PIDs (forma paralela P + I/s + D*N/(1+N/s), derivada filtrada Tf = Td/8)
[v.Kp1, v.Ki1, v.Kd1, v.N1] = ganhos_paralelos(c1);
[v.Kp2, v.Ki2, v.Kd2, v.N2] = ganhos_paralelos(c2);
v.uI1_fen = u1eq_fen;    v.uI2_fen = u2eq_fen;
v.uI1_mq  = u1eq_mq;     v.uI2_mq  = u2eq_mq;
% Modelo MQ
v.K_mq     = mq.K;       v.tau_mq  = mq.tau;    v.theta_mq = max(mq.theta, 1e-3);
v.uzm1_mq  = mq.uzm1;    v.uzm2_mq = mq.uzm2;   v.Ki2_mq   = mq.Ki2;
v.ud0_mq   = max(u1_ini_mq - mq.uzm1, 0);
v.h1_ref_mq  = cen.h1_0;          % ancora do escoamento q12 no modelo MQ
v.q12_ref_mq = q12_fen;
end

function R = simular_malha(P, cen, c1, c2)
% ---- =========================================================================
%  SIMULAR_MALHA  Roda o Simulink unico 'tanques_simu.slx' (2 diagramas)
% =========================================================================
%  R = simular_malha(P, cen, c1, c2)
%
%  O mesmo ensaio e aplicado AO MESMO TEMPO nos dois diagramas:
%    - azul    : planta fenomenologica nao linear (Torricelli)
%    - laranja : planta identificada por MQ (Etapa 3)
%
%  P   : parametros_planta() (P.mq e preenchido pela Etapa 3)
%  cen : struct do ensaio
%        .Tsim          tempo de simulacao [s]
%        .h1_0, .h2_0   niveis iniciais [cm] (iguais nos dois diagramas)
%        .modo1, .modo2 1 = automatico (PID), 0 = manual
%        .sp1, .sp2     setpoints [t, valor]          (modo automatico)
%        .uman1, .uman2 PWM manual [t, valor]          (modo manual)
%                       (vazio = PWM de equilibrio do diagrama fenomenologico)
%        .sigma_ruido   desvio-padrao do ruido de medicao [cm] (opcional, 0)
%  c1, c2 : PIDs das malhas 1 e 2 (criar_pid). Ignorados em modo manual.
%           Malha 2 usa acao direta: e2 = h2 - SP2 (ganhos positivos).
%
%  R.t, R.sp1, R.sp2 e, para cada diagrama (R.fen e R.mq): .h1 .h2 .u1 .u2
%  R.mq_valido = false se a Etapa 3 ainda nao foi rodada.
% =========================================================================

if nargin < 3 || isempty(c1), c1 = criar_pid(0, Inf, 0, 'manual'); end
if nargin < 4 || isempty(c2), c2 = criar_pid(0, Inf, 0, 'manual'); end
[v, cen, mq, R.mq_valido] = variaveis_simulink(P, cen, c1, c2);

% ---- 5. SIMULACAO
if ~isfile([P.modelo '.slx'])
    error('Simulink "%s.slx" nao encontrado. Rode construir_modelo_simulink.', P.modelo);
end
in = Simulink.SimulationInput(P.modelo);
in = in.setModelParameter('StopTime', num2str(cen.Tsim, '%.10g'), ...
                          'ZeroCrossControl', 'DisableAll');   % h1 parado em h_zm1 (chaveamento fisico)
campos = fieldnames(v);
for i = 1:numel(campos)
    in = in.setVariable(campos{i}, v.(campos{i}), 'Workspace', P.modelo);
end
out = sim(in);

% ---- 6. SAIDAS NUMA GRADE UNIFORME (periodo Ts do CLP)
R.t   = (0:P.Ts:cen.Tsim)';
R.sp1 = degraus_na_grade(cen.sp1, R.t);
R.sp2 = degraus_na_grade(cen.sp2, R.t);
for d = {'fen', 'mq'}
    for s = {'h1', 'h2', 'u1', 'u2'}
        ts = out.get([s{1} '_' d{1}]);
        R.(d{1}).(s{1}) = interp1(ts.Time, squeeze(ts.Data), R.t, 'previous', 'extrap');
    end
end
R.cen = cen;  R.c1 = c1;  R.c2 = c2;  R.modelo_mq = mq;   % (R.mq guarda os sinais)
end

% ---- ======================== FUNCOES AUXILIARES =============================
function s = completar(s, campo, padrao)
    if ~isfield(s, campo) || isempty(s.(campo)), s.(campo) = padrao; end
end

function [Kp, Ki, Kd, N] = ganhos_paralelos(c)
    Kp = c.Kp;
    if isfinite(c.Ti) && c.Ti > 0, Ki = c.Kp / c.Ti; else, Ki = 0; end
    Kd = c.Kp * c.Td;
    if c.Td > 0, N = 8 / c.Td; else, N = 100; end
end

function y = degraus_na_grade(tv, t)
    y = interp1([tv(:,1); max(t(end), tv(end,1)) + 1], [tv(:,2); tv(end,2)], ...
                t, 'previous', 'extrap');
end

function [mq, valido] = obter_mq(P)
    valido = true;
    if isfield(P, 'mq')
        mq = P.mq;
    else
        % Substituto: linearizacao fenomenologica em h10 (sem atraso).
        % O diagrama laranja roda, mas nao representa dados reais.
        valido = false;
        L  = linearizar_planta(P, P.h10, P.h20);
        mq = struct('K', L.K1, 'tau', L.tau1, 'theta', 0, ...
                    'uzm1', L.u10 - P.h10 / L.K1, 'uzm2', P.u_zm2, 'Ki2', L.Ki2);
    end
end


function L = linearizar_planta(P, h10, h20)
% LINEARIZAR_PLANTA  Ponto de equilibrio e modelo linear do modelo fenomenologico
%   L = linearizar_planta(P, h10, h20)
%
%   Equacoes nao lineares:
%     A1 dh1/dt = Kb_pwm1*(u1 - u_zm1) - C12*sqrt(h1 - h_zm1 + h_queda)
%     A2 dh2/dt = C12*sqrt(h1 - h_zm1 + h_queda) - Kb_pwm2*(u2 - u_zm2)
%   Linearizacao por Taylor em (h10, h20, u10, u20):
%     alpha1 = dq12/dh1 = C12 / (2*sqrt(h10 - h_zm1 + h_queda))
%
%   Campos: q12_0, u10, u20, alpha1, K1, tau1, K21, Ki2, A, B, C, D,
%           G11, G12, G21, G22, G (2x2), ss_lin
if nargin < 3, h20 = h10; end
L.h10   = h10;
L.h20   = h20;
L.q12_0 = P.C12 * sqrt(h10 - P.h_zm1 + P.h_queda);
L.u10   = P.u_zm1 + L.q12_0 / P.Kb_pwm1;
L.u20   = P.u_zm2 + L.q12_0 / P.Kb_pwm2;

L.alpha1 = P.C12 / (2 * sqrt(h10 - P.h_zm1 + P.h_queda));
L.K1     = P.Kb_pwm1 / L.alpha1;     % Ganho estatico de G11 [cm/%]
L.tau1   = P.A1 / L.alpha1;          % Constante de tempo de G11 [s]
L.K21    = P.Kb_pwm1 / P.A2;         % Ganho de G21 [cm/(s.%)]
L.Ki2    = P.Kb_pwm2 / P.A2;         % Ganho integrador de |G22| [cm/(s.%)]

L.A = [-L.alpha1 / P.A1, 0;
        L.alpha1 / P.A2, 0];
L.B = [P.Kb_pwm1 / P.A1, 0;
       0,               -P.Kb_pwm2 / P.A2];
L.C = eye(2);
L.D = zeros(2);
L.ss_lin = ss(L.A, L.B, L.C, L.D);

L.G11 = tf(L.K1, [L.tau1, 1]);
L.G12 = tf(0, 1);
L.G21 = tf(L.K21, [L.tau1, 1, 0]);
L.G22 = tf(-L.Ki2, [1, 0]);
L.G   = [L.G11, L.G12; L.G21, L.G22];
end


function imprimir_indices(titulo, nomes, idx1, idx2)
% Tabela de indices de malha fechada (uma planta): idx1/idx2 = malhas 1 e 2
fprintf('==========================================================================================\n');
fprintf('  %s\n', titulo);
fprintf('==========================================================================================\n');
fprintf('%-22s | Malha  |    IAE |    ISE |     ITAE |      ITSE |    TV | Mp[%%]\n', 'Controlador');
fprintf('------------------------------------------------------------------------------------------\n');
for i = 1:numel(nomes)
    for mlh = 1:2
        if mlh == 1, a = idx1{i}; nome = nomes{i}; else, a = idx2{i}; nome = ''; end
        fprintf('%-22s | TK-10%d | %6.1f | %6.1f | %8.1f | %9.1f | %5.0f | %5.1f\n', ...
            nome, mlh, a.IAE, a.ISE, a.ITAE, a.ITSE, a.TV, a.Mp);
    end
end
fprintf('==========================================================================================\n\n');
end

function c = criar_pid(Kp, Ti, Td, nome)
% CRIAR_PID  Estrutura padrao de um PID: C(s) = Kp*(1 + 1/(Ti*s) + Td*s)
%   c = criar_pid(Kp, Ti, Td, nome)
%   Campos: Kp, Ti, Td, Ki = Kp/Ti, Kd = Kp*Td, nome.
%   Ti = Inf gera um controlador sem acao integral (Ki = 0).
if nargin < 4, nome = ''; end
c.Kp   = Kp;
c.Ti   = Ti;
c.Td   = Td;
c.Ki   = Kp / Ti;
c.Kd   = Kp * Td;
c.nome = nome;
end


function c = sintonia_pid(metodo, mdl, lambda)
% SINTONIA_PID  Regras de sintonia PID (slides do Prof. Moises Tavares)
%   c = sintonia_pid(metodo, mdl, lambda)
%
%   mdl    : struct do modelo do processo
%            - FOPDT (autorregulatorio): mdl.K, mdl.tau, mdl.theta
%            - Integrador:               mdl.Ki, mdl.theta   (G = Ki*e^(-theta s)/s)
%   lambda : constante de tempo desejada em malha fechada [s] (IMC/SIMC)
%
%   Metodos FOPDT     : 'IMC-PI', 'IMC-PID', 'CHR-servo-PI', 'CHR-servo-PID',
%                       'CHR-reg-PID', 'CHR-20-PID', 'ITAE-PI', 'ITAE-PID'
%   Metodos integrador: 'SIMC-PI', 'SIMC-PID'
%
%   Retorna struct de criar_pid (Kp, Ti, Td, Ki, Kd, nome).
if nargin < 3, lambda = NaN; end
th = mdl.theta;

switch upper(metodo)
    % ----------------------- FOPDT (TK-101) ------------------------------
    case 'IMC-PI'                           % IMC com atraso (PI)
        Kp = mdl.tau / (mdl.K * (lambda + th));  Ti = mdl.tau;  Td = 0;
        nome = sprintf('IMC PI (lambda=%gs)', lambda);
    case 'IMC-PID'                          % IMC-PID com atraso (Pade 1a ordem)
        Kp = (2*mdl.tau + th) / (mdl.K * (2*lambda + th));
        Ti = mdl.tau + th/2;
        Td = (mdl.tau * th) / (2*mdl.tau + th);
        nome = sprintf('IMC PID (lambda=%gs)', lambda);
    case 'CHR-SERVO-PI'                     % CHR servo sem sobressinal
        exigir_atraso(th, metodo);
        Kp = 0.35 * mdl.tau / (mdl.K * th);  Ti = 1.16 * mdl.tau;  Td = 0;
        nome = 'CHR PI (servo, 0%)';
    case 'CHR-SERVO-PID'
        exigir_atraso(th, metodo);
        Kp = 0.60 * mdl.tau / (mdl.K * th);  Ti = mdl.tau;  Td = 0.50 * th;
        nome = 'CHR PID (servo, 0%)';
    case 'CHR-REG-PID'                      % CHR regulatorio sem sobressinal
        exigir_atraso(th, metodo);
        Kp = 0.95 * mdl.tau / (mdl.K * th);  Ti = 2.375 * th;  Td = 0.421 * th;
        nome = 'CHR PID (regulatorio)';
    case 'CHR-20-PID'                       % CHR servo com 20 % de sobressinal
        exigir_atraso(th, metodo);
        Kp = 0.95 * mdl.tau / (mdl.K * th);  Ti = 1.357 * mdl.tau;  Td = 0.473 * th;
        nome = 'CHR PID (servo, 20%)';
    case 'ITAE-PI'                          % ITAE servo
        exigir_atraso(th, metodo);
        r  = th / mdl.tau;
        Kp = 0.586 * r^(-0.916) / mdl.K;  Ti = mdl.tau / (1.030 * r^(-0.165));  Td = 0;
        nome = 'ITAE PI (servo)';
    case 'ITAE-PID'
        exigir_atraso(th, metodo);
        r  = th / mdl.tau;
        Kp = 0.965 * r^(-0.850) / mdl.K;
        Ti = mdl.tau / (0.796 * r^(-0.147));
        Td = mdl.tau * 0.308 * r^(0.929);
        nome = 'ITAE PID (servo)';

    % ----------------------- INTEGRADOR (TK-102) -------------------------
    case 'SIMC-PI'                          % Skogestad: polos duplos (zeta = 1)
        Kp = 1 / (mdl.Ki * (lambda + th));  Ti = 4 * (lambda + th);  Td = 0;
        nome = sprintf('SIMC PI (lambda=%gs)', lambda);
    case 'SIMC-PID'                         % SIMC + acao D pequena (theta/2)
        Kp = 1 / (mdl.Ki * (lambda + th));  Ti = 4 * (lambda + th);  Td = th / 2;
        nome = sprintf('SIMC PID (lambda=%gs)', lambda);

    otherwise
        error('Metodo de sintonia "%s" desconhecido.', metodo);
end
c = criar_pid(Kp, Ti, Td, nome);
end

function exigir_atraso(th, metodo)
    if ~(th > 0)
        error('O metodo %s exige atraso theta > 0.', metodo);
    end
end


function imprimir_tabela_pid(titulo, lista)
% IMPRIMIR_TABELA_PID  Imprime uma tabela de controladores PID
%   imprimir_tabela_pid(titulo, {c1, c2, ...})  (structs de criar_pid)
fprintf('==========================================================================================\n');
fprintf('  %s\n', titulo);
fprintf('==========================================================================================\n');
fprintf('%-32s | %8s | %8s | %8s | %9s | %8s\n', 'Metodo', 'Kp', 'Ti [s]', 'Td [s]', 'Ki=Kp/Ti', 'Kd=Kp*Td');
fprintf('------------------------------------------------------------------------------------------\n');
for i = 1:numel(lista)
    c = lista{i};
    fprintf('%-32s | %8.3f | %8.2f | %8.2f | %9.4f | %8.3f\n', ...
        c.nome, c.Kp, c.Ti, c.Td, c.Ki, c.Kd);
end
fprintf('==========================================================================================\n\n');
end


function m = metricas_ajuste(y_real, y_mod)
% METRICAS_AJUSTE  Qualidade de ajuste de um modelo a dados medidos
%   m = metricas_ajuste(y_real, y_mod)
%   Campos: fit [%] (NRMSE), vaf [%], r2, rmse, mae.
y_real = y_real(:);  y_mod = y_mod(:);
e = y_real - y_mod;
d = y_real - mean(y_real);
m.fit  = 100 * (1 - norm(e) / max(norm(d), 1e-9));
m.vaf  = 100 * (1 - var(e) / max(var(y_real), 1e-12));
m.r2   = 1 - sum(e.^2) / max(sum(d.^2), 1e-12);
m.rmse = sqrt(mean(e.^2));
m.mae  = mean(abs(e));
end


function idx = indices_malha_fechada(t, sp, h, u, janela_Mp)
% INDICES_MALHA_FECHADA  Indices de desempenho de uma malha de controle
%   idx = indices_malha_fechada(t, sp, h, u, janela_Mp)
%   t, sp, h, u : vetores coluna na mesma grade de tempo
%   janela_Mp   : tempo apos cada degrau de setpoint usado p/ o sobressinal [s]
%
%   Campos: IAE, ISE, ITAE, ITSE, TV (variacao total do PWM) e Mp [%]
%   (maior sobressinal entre todos os degraus de setpoint do ensaio).
t = t(:); sp = sp(:); h = h(:); u = u(:);
e = sp - h;
idx.IAE  = trapz(t, abs(e));
idx.ISE  = trapz(t, e.^2);
idx.ITAE = trapz(t, t .* abs(e));
idx.ITSE = trapz(t, t .* e.^2);
idx.TV   = sum(abs(diff(u)));

% Sobressinal: para cada degrau de setpoint, quanto a saida passa do alvo
idx.Mp = 0;
k_deg = find(abs(diff(sp)) > 1e-9) + 1;
for k = k_deg(:)'
    sp_ini = sp(k-1);  sp_fim = sp(k);
    win    = (t >= t(k)) & (t < t(k) + janela_Mp);
    if sp_fim > sp_ini
        ultrapassa = max(h(win)) - sp_fim;
    else
        ultrapassa = sp_fim - min(h(win));
    end
    idx.Mp = max(idx.Mp, 100 * max(ultrapassa, 0) / abs(sp_fim - sp_ini));
end
end


function t = texto_robustez(r)
% Colunas GM[dB], PM[graus], Ms - ou INSTAVEL quando a malha fechada e instavel
    if r.estavel
        t = sprintf('%13.1f %6.1f %5.2f', r.GM_dB, r.PM_deg, r.Ms);
    else
        t = sprintf('%26s', 'INSTAVEL');
    end
end

function r = robustez_frequencia(c, Gp, w)
% ROBUSTEZ_FREQUENCIA  Margens e pico de sensibilidade de C(s)*Gp(s)
%   r = robustez_frequencia(c, Gp, w)
%   c  : struct PID (criar_pid); derivada filtrada com Tf = Td/8
%   Gp : planta SISO com ganho POSITIVO (para a malha 2 use -G22)
%   w  : grade de frequencias [rad/s]
%   Campos: estavel, GM_dB, PM_deg, Ms, S_mag (|S(jw)| na grade w), L (malha aberta)
%   Malha fechada instavel: estavel = false, GM/PM = NaN e Ms = Inf.
s = tf('s');
C = c.Kp;
if isfinite(c.Ti), C = C + c.Kp / (c.Ti * s); end
if c.Td > 0,       C = C + c.Kp * c.Td * s / ((c.Td/8) * s + 1); end
L = C * Gp;
am = allmargin(L);                       % funciona tambem com atraso
r.estavel = am.Stable;
% Margem de ganho: so cruzamentos de -180 graus em frequencia > 0
% (com integrador + PI a fase ja e -180 em w = 0, o que nao e margem real)
ok = am.GMFrequency > 1e-6 & isfinite(am.GainMargin);
if any(ok), r.GM_dB = 20*log10(min(am.GainMargin(ok))); else, r.GM_dB = Inf; end
if isempty(am.PhaseMargin), r.PM_deg = NaN; else, r.PM_deg = min(am.PhaseMargin); end
Lw      = squeeze(freqresp(L, w));
r.S_mag = abs(1 ./ (1 + Lw));
r.Ms    = max(r.S_mag);
if ~r.estavel                            % margens e Ms nao valem p/ malha instavel
    r.GM_dB = NaN;  r.PM_deg = NaN;  r.Ms = Inf;
end
r.L     = L;
end


function [t, u, y] = ler_dados_vtscada(arquivo, col)
% LER_DADOS_VTSCADA  Le um CSV exportado do VTScada e limpa os dados
%   [t, u, y] = ler_dados_vtscada(arquivo, col)
%   col: struct com os indices das colunas: col.t, col.mv, col.pv
%
%   O VTScada grava a media de cada intervalo de log: quando um degrau
%   acontece no meio do intervalo, aparece UMA amostra com valor
%   intermediario (ex.: 23,55 % entre 0 e 30 %). Para a MV, essas amostras
%   sao substituidas pelo valor seguinte (a entrada real e um degrau).
%   A PV e devolvida como foi gravada.
if ~isfile(arquivo)
    error('Arquivo "%s" nao encontrado na pasta do projeto.', arquivo);
end
T = readtable(arquivo, 'VariableNamingRule', 'preserve');
t = T{:, col.t} - T{1, col.t};
u = T{:, col.mv};
y = T{:, col.pv};

% Amostra "de transicao": valor diferente do anterior E do seguinte
trans = false(size(u));
trans(2:end-1) = (u(2:end-1) ~= u(1:end-2)) & (u(2:end-1) ~= u(3:end)) ...
               & (u(1:end-2) ~= u(3:end));
for k = flip(find(trans))'
    u(k) = u(k+1);
end
end


function y = sim_tk101_fen(t, u, P, Cd, uzm)
% Integracao rapida so de TK-101 (usada na varredura de calibracao).
% Mesmas equacoes do diagrama azul do Simulink.
    C12 = Cd * P.a12 * sqrt(2 * P.g);
    Kb  = P.Qmax1 / (100 - uzm);
    y = zeros(size(t));  h = 0;
    for k = 1:numel(t) - 1
        n  = max(round((t(k+1) - t(k)) / 0.02), 1);
        dt = (t(k+1) - t(k)) / n;
        Q  = Kb * max(u(k) - uzm, 0);
        for j = 1:n
            q = (h > P.h_zm1) * C12 * sqrt(max(h - P.h_zm1 + P.h_queda, 0));
            h = min(max(h + dt * (Q - q) / P.A1, 0), P.hmax);
        end
        y(k+1) = h;
    end
end

function s = ternario(cond, a, b)
    if cond, s = a; else, s = b; end
end

function imprimir_clp(titulo, acao, c, c_atual, Ts)
    fprintf('  %s | acao %s\n', titulo, acao);
    fprintf('    Kp = %8.3f %%/cm      (atual %7.3f, %+5.0f %%)\n', c.Kp, c_atual.Kp, 100*(c.Kp/c_atual.Kp - 1));
    fprintf('    Ki = %8.4f %%/(cm.s)  (atual %7.4f, %+5.0f %%)   Ti = %.2f s\n', ...
        c.Ki, c_atual.Ki, 100*(c.Ki/c_atual.Ki - 1), c.Ti);
    if c_atual.Kd > 0
        fprintf('    Kd = %8.3f %%.s/cm    (atual %7.3f, %+5.0f %%)   Td = %.2f s\n', ...
            c.Kd, c_atual.Kd, 100*(c.Kd/c_atual.Kd - 1), c.Td);
    else
        fprintf('    Kd = %8.3f %%.s/cm    Td = %.2f s\n', c.Kd, c.Td);
    end
    fprintf('    Periodo de amostragem = %.2f s\n', Ts);
end

function [t, sp, mv, pv] = ler_malha_fechada(arquivo, col)
    T  = readtable(arquivo, 'VariableNamingRule', 'preserve');
    t  = T{:, col.t} - T{1, col.t};
    sp = T{:, col.sp};  mv = T{:, col.mv};  pv = T{:, col.pv};
end

function m = so_mudancas(t, v)
% Converte um sinal amostrado em [instante, valor] so nas mudancas
    k = [1; find(diff(v) ~= 0) + 1];
    m = [t(k), v(k)];
end