import simpleaudio as sa
import audioop
import wave


def play_object(path, start_at=0.0, volume_mul=1.0):
	with wave.open(path, "rb") as wav:
		num_channels = wav.getnchannels()
		bytes_per_sample = wav.getsampwidth()
		sample_rate = wav.getframerate()
		total_frames = wav.getnframes()
		frames_to_skip = int(start_at * sample_rate)
		if frames_to_skip < total_frames:
			wav.setpos(frames_to_skip)
		remaining_frames = wav.readframes(total_frames - frames_to_skip)
	boosted_frames = audioop.mul(remaining_frames, bytes_per_sample, volume_mul)

	return sa.play_buffer(boosted_frames, num_channels, bytes_per_sample, sample_rate)


