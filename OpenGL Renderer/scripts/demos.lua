-- demo(title, fn) adds a button. editor.pixel() = 1 screen pixel in world units.

demo("Part 1: 8 cubic Bezier joined C2", function()
	local cx, cy = editor.canvas_center()
	local px = editor.pixel()
	local w, amp = 120 * px, 80 * px

	local curve
	for k = 0, 7 do
		curve = editor.add_bezier()
		local x0 = cx + (k - 4) * w
		for i = 0, 3 do
			local x = x0 + i * w / 3
			curve:add_point(x, cy + amp * math.sin(x / w * 1.7))
		end
		if k > 0 then curve:set_continuity(2) end
	end
	editor.apply_joins()
	curve:select()
end)

demo("Part 2: 20-pt cubic B-Spline (local)", function()
	local cx, cy = editor.canvas_center()
	local px = editor.pixel()
	local totalW, amp = 780 * px, 110 * px

	local curve = editor.add_bspline(3, "clamped")
	curve:set_label("Local control (20 pts)")
	for i = 0, 19 do
		local u = i / 19
		curve:add_point(cx + (u - 0.5) * totalW,
		                cy + amp * math.sin(u * 3 * math.pi) * (0.6 + 0.4 * math.cos(u * math.pi)))
	end
	curve:select()
end)

demo("Part 2: Uniform vs Non-Uniform cubic", function()
	local cx, cy = editor.canvas_center()
	local px = editor.pixel()
	local totalW, amp = 540 * px, 110 * px
	local M = 8

	local uniform    = editor.add_bspline(3, "uniform")
	local nonUniform = editor.add_bspline(3, "custom")
	uniform:set_label("Cubic Uniform")
	nonUniform:set_label("Cubic Non-Uniform")

	for i = 0, M - 1 do
		local u = i / (M - 1)
		local x = cx + (u - 0.5) * totalW
		local y = cy + ((i % 2 == 0) and -amp or amp) * 0.65
		uniform:add_point(x, y - 70 * px)
		nonUniform:add_point(x, y + 70 * px)
	end
	nonUniform:non_uniform_knots()
	nonUniform:select()
end)

-- Interior knot with multiplicity p = 3: the curve passes through P3
demo("Part 2: Clamped + interior interp.", function()
	local cx, cy = editor.canvas_center()
	local px = editor.pixel()
	local totalW, amp = 560 * px, 120 * px
	local M = 7

	local curve = editor.add_bspline(3, "clamped")
	curve:set_label("Interp. P3 (mult p=3)")
	for i = 0, M - 1 do
		local u = i / (M - 1)
		local y
		if i == 3 then y = -amp
		elseif i % 2 == 0 then y = amp * 0.45
		else y = -amp * 0.2 end
		curve:add_point(cx + (u - 0.5) * totalW, cy + y)
	end
	curve:interpolate_by_knot(3)
	curve:select()
end)

demo("Part 2: All 4 conics", function()
	local cx, cy = editor.canvas_center()
	local s = editor.pixel()
	local dx, dy = 220 * s, 145 * s

	editor.add_circle(cx - dx, cy - dy, 95 * s)
	editor.add_ellipse(cx + dx, cy - dy, 130 * s, 75 * s, 0.25)
	editor.add_parabola(cx - dx, cy + dy + 40 * s, 120 * s, -130 * s)
	editor.add_hyperbola(cx + dx, cy + dy, 45 * s, 60 * s, 1.3, true)
	editor.add_hyperbola(cx + dx, cy + dy, 45 * s, 60 * s, 1.3, false):select()
end)
