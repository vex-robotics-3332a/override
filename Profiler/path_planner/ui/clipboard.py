"""Cut, copy and paste of actions and motion segments, shared across routines."""

from model.serialize import action_items_from_json, action_items_to_json, segment_from_json, segment_to_json
from ui.action_items import MotionAction, StartAction


# Copied actions or segments, shared across routines: {"kind": "actions" | "segments", "items": [...]}.
shared_clipboard: dict = {"data": None}


class ClipboardMixin:
    def _selection_label(self) -> str:
        if self._selected_segment is not None:
            motion = self._selected_segment[0].motion
            n = len(self._multi_segments)
            return motion.segment_label(self._multi_segments[0]) if n == 1 else f"{n} segments"
        groups = self._groups_in_selection()
        if groups and sum(len(self._group_members(g)) for g in groups) == len(self._multi):
            if len(groups) == 1:
                return f'group "{groups[0].name}"'
            return f"{len(groups)} groups"
        if self._selected_group is not None:
            return f'group "{self._selected_group.name}"'
        actions = [a for a in self._multi if not isinstance(a, StartAction)]
        return actions[0].name if len(actions) == 1 else f"{len(actions)} items"

    def _selection_clip(self) -> dict | None:
        if self._selected_segment is not None:
            motion = self._selected_segment[0]
            return {
                "kind": "segments",
                "items": [segment_to_json(motion.motion.segments[i]) for i in self._multi_segments],
            }
        actions = [a for a in self._multi if not isinstance(a, StartAction)]
        if not actions:
            if self._multi:
                self._toast("Start can't be copied.")
            return None
        items = action_items_to_json(actions)
        # Keep a group only when all of it was copied.
        for action, item in zip(actions, items):
            group = action.group
            if group is not None and not all(
                any(m is a for a in actions) for m in self._group_members(group)
            ):
                item.pop("group", None)
        return {"kind": "actions", "items": items}

    def copy_selection(self) -> bool:
        clip = self._selection_clip()
        if clip is None:
            return False
        shared_clipboard["data"] = clip
        self._toast(f"Copied {self._selection_label()}")
        self._rebuild_list()
        return True

    def cut_selection(self) -> bool:
        if self._selected_segment is not None:
            motion = self._selected_segment[0]
            picked = list(self._multi_segments)
            if len(picked) >= len(motion.motion.segments):
                self._toast("A motion needs at least one segment. Cut the motion instead.")
                return False
            label = self._selection_label()
            shared_clipboard["data"] = self._selection_clip()
            for i in sorted(picked, reverse=True):
                motion.motion.segments.pop(i)
            prev = self.previous_action(motion)
            motion.motion.enforce_g1(previous_pose=prev.end_pose() if prev is not None else None)
            first = min(picked)
            # Leave the segment before the gap selected so ⌘V puts them back.
            self._set_selection_state(motion, (motion, first - 1) if first > 0 else None)
            self._apply_selection(True)
            self.commit_history()
            self._toast(f"Cut {label}")
            return True

        clip = self._selection_clip()
        if clip is None:
            return False
        label = self._selection_label()
        removed = [a for a in self._multi if not isinstance(a, StartAction)]
        first_index = self.actions.index(removed[0])
        first_group = removed[0].group
        shared_clipboard["data"] = clip
        self.actions = [a for a in self.actions if not any(a is r for r in removed)]
        # Select what preceded the cut so ⌘V puts it back in place.
        anchor = self.actions[first_index - 1]
        if anchor.group is not None and anchor.group is not first_group:
            self.select_many(self._group_members(anchor.group), group=anchor.group)
        else:
            self.select(anchor)
        self.commit_history()
        self._toast(f"Cut {label}")
        return True

    def paste(self) -> bool:
        clip = shared_clipboard["data"]
        if clip is None:
            self._toast("Nothing to paste.")
            return False
        if clip["kind"] == "segments":
            return self._paste_segments(clip["items"])
        return self._paste_actions(clip["items"])

    def _paste_segments(self, items: list[dict]) -> bool:
        if self._selected_segment is not None:
            motion = self._selected_segment[0]
            at = max(self._multi_segments) + 1
        elif len(self._multi) == 1 and isinstance(self.selected, MotionAction):
            motion = self.selected
            at = len(motion.motion.segments)
        else:
            self._toast("Segments can only be pasted into a motion. Select a motion or one of its segments.")
            return False
        new = [segment_from_json(s) for s in items]
        motion.motion.segments[at:at] = new
        prev = self.previous_action(motion)
        motion.motion.enforce_g1(previous_pose=prev.end_pose() if prev is not None else None)
        self._propagate_g1_from_action(motion)
        self._set_selection_state(
            motion, (motion, at + len(new) - 1), segments=list(range(at, at + len(new)))
        )
        self._apply_selection(True)
        self.commit_history()
        return True

    def _paste_actions(self, items: list[dict]) -> bool:
        if self._selected_segment is not None:
            self._toast("Can't paste actions into a motion's segments. Select an action to paste after it.")
            return False
        new = action_items_from_json(items)
        if not new:
            return False
        has_groups = any(a.group is not None for a in new)
        index, join = len(self.actions), None
        if self._multi:
            last = self._multi[-1]
            index = self.actions.index(last) + 1
            group = last.group
            if group is not None:
                if self._selected_group is group or has_groups:
                    # Groups don't nest: land after the whole group.
                    index = self.actions.index(self._group_members(group)[-1]) + 1
                else:
                    join = group
        for action in new:
            if action.group is None:
                action.group = join
        self.actions[index:index] = new
        # Keep the path continuous into, through and out of the pasted block.
        for source in [self.previous_action(new[0]), *new]:
            if source is not None and source.end_pose() is not None:
                self._propagate_g1_from_action(source)
        first_group = new[0].group
        whole_group = (
            first_group is not None
            and join is None
            and all(a.group is first_group for a in new)
        )
        self.select_many(new, group=first_group if whole_group else None)
        self.commit_history()
        return True
