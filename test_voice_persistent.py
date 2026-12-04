import unittest
from unittest.mock import Mock
from test_voice_service import VoiceTests

class PersistentTests(unittest.TestCase):
    setUp = VoiceTests.setUp
    enroll = VoiceTests.enroll
    event = VoiceTests.event
    spoken_start = VoiceTests.spoken_start

    def test_page_departure_does_not_cancel_confirmed_control_and_returning_owner_can_disable(self):
        s=self.enroll({**self.draft, 'persistent':True})
        self.now+=3600
        self.voice.watch(self.drive)
        state=self.voice.status()
        self.assertTrue(state['persistent'] and state['driveAuthorized'])
        self.assertEqual(state['expires_ms'],0)
        self.assertEqual(self.voice.refresh({**self.refresh,'lease':'wrong'})[0],409)
        self.assertEqual(self.voice.refresh(self.refresh)[0],200)
        self.assertEqual(self.voice.disable(self.key)[0],403)
        self.event(s,'wake')
        self.assertEqual(self.wiggle.return_value.run.call_count,1)
        self.routes.start.assert_not_called()
        self.event(s,'command',command='go_to_waypoint')
        self.spoken_start(s)
        self.routes.start.assert_called_once()
        self.assertEqual(self.voice.disable(self.refresh)[0],200)
        self.assertFalse(self.voice.status()['enabled'])
        self.assertEqual(self.voice.refresh(self.refresh)[0],409)

    def test_unconfirmed_pending_request_expires_without_grant_and_ignores_late_events(self):
        s=self.enroll({**self.draft,'persistent':True},confirm=False)
        self.assertFalse(self.voice.status()['persistent'])
        self.now+=1.9
        self.voice.watch(self.drive)
        self.assertEqual(self.voice.refresh(self.refresh)[0],409)
        self.spoken_start(s)
        self.wiggle.assert_not_called()
        self.routes.start.assert_not_called()

    def test_mic_test_requires_no_drive_and_reject_feedback_remains_passive(self):
        s=self.enroll({**self.key,'persistent':True})
        self.now+=3600
        self.voice.watch(None)
        self.event(s,'heard',text='Possible: hey bot box',accepted=False,reason='Open recognizer returned no words')
        self.assertTrue(self.voice.status()['enabled'])
        self.assertFalse(self.voice.status()['driveAuthorized'])
        self.assertEqual(self.voice.status()['reason'],'Open recognizer returned no words')
        self.wiggle.assert_not_called()
        self.motor.assert_not_called()
        self.routes.start.assert_not_called()
        self.voice.watch({**self.drive,'estop':True})
        self.assertFalse(self.voice.status()['enabled'])

    def test_drive_transitions_revoke_even_after_hours_without_tab(self):
        for i, changes in enumerate(({'armed':False},{'online':False},{'driver':'gamepad'},
                                     {'web_arm_session':'new'},{'fault':1},{'estop':True},{'level':2})):
            self.key['draftId'] = 'b'*15+str(i)
            self.drive['web_arm_session']='original'
            s=self.enroll({**self.draft,**self.key,'persistent':True})
            self.now+=3600
            self.voice.watch({**self.drive,**changes})
            self.assertFalse(self.voice.status()['enabled'], changes)
            self.spoken_start(s)
        self.routes.start.assert_not_called()

    def test_same_draft_with_wrong_lease_cannot_control_confirmed_session(self):
        s=self.enroll({**self.draft,'persistent':True})
        self.assertEqual(self.voice.disable({**self.refresh,'lease':'wrong'})[0],403)
        self.assertEqual(self.voice.refresh({**self.refresh,'id':'otherowner11'})[0],409)
        self.assertIs(self.voice.session,s)
        self.voice.cancel('Drive stopped',forget_arm=True)
        self.assertIsNone(self.voice.session)
        self.spoken_start(s)
        self.routes.start.assert_not_called()

    def test_pending_confirmation_rechecks_actual_arm_epoch(self):
        self.drive['web_arm_session']='old'
        s=self.enroll({**self.draft,'persistent':True},confirm=False)
        self.drive['web_arm_session']='new'
        self.assertEqual(self.voice.refresh(self.refresh)[0],409)
        self.assertIsNone(self.voice.session)
        self.spoken_start(s)
        self.wiggle.assert_not_called()

if __name__=='__main__': unittest.main()
