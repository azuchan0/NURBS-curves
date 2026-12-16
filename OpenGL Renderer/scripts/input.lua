-- bind(key, fn): key = lowercase char or "delete", "escape", "enter", "home", "up", "f1"...
-- F5 reloads the scripts.

bind("+", function() editor.set_points(editor.get_points() + 10) end)
bind("-", function() editor.set_points(editor.get_points() - 10) end)

bind("d",      editor.duplicate_selected_points)
bind("delete", editor.delete_selected_points)
bind("n",      editor.new_curve)
bind("home",   editor.reset_view)
bind("enter",  editor.stop_window_edit)

bind("escape", function()
	if editor.is_editing_window() then
		editor.stop_window_edit()
	else
		editor.deselect_points()
	end
end)
