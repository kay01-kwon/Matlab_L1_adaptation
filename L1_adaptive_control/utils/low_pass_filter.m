function output = low_pass_filter(output_old, input, dt ,freq_cutoff)
%LOW_PASS_FILTER 이 함수의 요약 설명 위치
%   자세한 설명 위치
output = exp(-2*pi*freq_cutoff*dt)*output_old + (1-exp(-2*pi*freq_cutoff*dt))*input;
end

