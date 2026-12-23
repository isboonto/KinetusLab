function R = case04_margins
%CASE04  Stability margins of PID x mass-spring-damper, without and with a delay of 5 ms.
s = tf('s');
G = 1/(s^2 + 2*s + 20);
C = pid(200, 400, 20, 1/200);
R = zeros(0, 2);
for d = [0 0.005]
    [Gm, Pm, Wcg, Wcp] = margin(C*G*exp(-d*s));
    tag = 'cont'; if d > 0, tag = 'delay5ms'; end
    v = [20*log10(Gm) kl_value(['margin_' tag '_gm']); Wcg kl_value(['margin_' tag '_wpc']); ...
         Pm kl_value(['margin_' tag '_pm']); Wcp kl_value(['margin_' tag '_wgc'])];
    R = [R; v]; %#ok<AGROW>
    fprintf('delay %g s: Gm %.4f / %.4f dB at %.4f / %.4f,  Pm %.4f / %.4f deg at %.4f / %.4f rad/s\n', d, v');
end
end
