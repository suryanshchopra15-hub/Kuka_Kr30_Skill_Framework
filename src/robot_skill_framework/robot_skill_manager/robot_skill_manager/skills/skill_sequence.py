from robot_skill_manager.skills.base_skill import BaseSkill


class SkillSequence(BaseSkill):
    """Execute a sequence of skills in order."""

    def __init__(self, skills, name="skill_sequence"):
        self._skills = list(skills)
        self._name = name

    @property
    def name(self):
        """Return the sequence name."""
        return self._name

    def execute(self):
        """Execute every skill in sequence."""
        for skill in self._skills:
            result = skill.execute()

            if not result:
                return False

        return True
