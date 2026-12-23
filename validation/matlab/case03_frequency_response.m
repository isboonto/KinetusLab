function R = case03_frequency_response
%CASE03  Bode diagram measured with a stepped sine in the simulation against bode(). Two masses, F to x2.
A = [0 0 1 0; 0 0 0 1; -60 20 -0.7 0.2; 40 -40 0.4 -0.4];
G = ss(A, [0;0;0;2], [0 1 0 0], 0);
T = load_kl('freq_two_mass');
H = squeeze(freqresp(G, T.w));
d = 10.^(T.mag_db/20).*exp(1i*deg2rad(T.phase_deg))./H;
R.w = T.w; R.mag_kl = T.mag_db; R.ph_kl = T.phase_deg; R.G = G;
R.e_mag = 20*log10(abs(d)); R.e_ph = rad2deg(angle(d));
fprintf('largest error: %.3f dB, %.2f deg\n', max(abs(R.e_mag)), max(abs(R.e_ph)));
end
