function angle = wrap_angle_pi(angle)
    angle = mod(angle + pi, 2 * pi) - pi;
end
