## The image's properties

Four properties of the image are measured, each from 0 to 1.

| Property | How it is measured |
|----------|--------------------|
| contrast | standard deviation of the gray values |
| noise | median absolute value of the Laplacian |
| edge density | share of pixels with a strong gradient |
| dynamic range | spread from the 5th to the 95th percentile |

They suggest a profile for the image. An image like most photos gets 50 on every slider and factors of 1, and only unusual properties move them. More noise lowers detail and precision and raises gap tolerance, min length and the noise factor. Many edges lower gap tolerance and raise min length, a wide dynamic range raises precision, and the contrast moves the contrast factor.
